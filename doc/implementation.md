# Implementation and deployment notes

## LibraryF v1.24 localization changes

With the load budget enabled and `fasterlio.skip_lidar_num >= 2`, localization skips the secondary point fit and its index. NDT gating and dead-reckoning fallback remain enabled. This decision follows the configured scan decimation, irrespective of the number of CPUs. Full-rate tracking keeps the previous refinement path.

Online only, a valid candidate with confidence at least 2.4 and a retained vote can request the next scan after 0.18 s instead of 0.35 s. A ready final search can be consumed before the usual rate gate. Recognition is still asynchronous. Three confirmations, the final exhaustive proposal pass, motion checks and current-scan alignment remain required. This scheduling change does not lower any acceptance threshold.

Failed fixed-point attempts retain only the most recent pose used for retry distance. Each timer label retains up to 2,000 recent durations. Writers, clears and snapshot copies use the same mutex. Timed work, sorting and file I/O stay outside the lock.

## 1. Runtime layout

| Component | Source | Responsibility |
|---|---|---|
| Applications | `src/app/run_*.cc` | Arguments, configuration, lifecycle, four-way oneTBB limit |
| Mapping system | `src/core/system/slam.cc` | Offline callbacks, online sensor queue, viewer, loop closure, map-save service |
| Localization system | `src/core/system/loc_system.cc` | ROS input, initial pose, pose/TF output, shutdown |
| Bag reader | `src/wrapper/bag_io.{h,cc}` | SQLite/CDR reading and native message deserialization |
| SLAM input recorder | `src/wrapper/slam_recorder.{h,cc}`, `msg/SlamInput.msg` | Bounded asynchronous recording of synchronized inputs and exact-value debug replay |
| LiDAR odometry | `src/core/lio/laser_mapping.cc` | Input pairing, ESKF update, local point-to-plane registration, keyframes |
| Preprocessing / deskew | `src/core/lio/pointcloud_preprocess.cc`, `imu_processing.hpp` | Sensor-specific point times and motion compensation |
| Filter | `src/core/lio/eskf.{hpp,cc}`, `src/common/nav_state.h` | State propagation, covariance, iterated measurement update |
| Loop closure | `src/core/loop_closing/loop_closing.cc`, `src/core/miao` | Candidate registration and pose graph optimization |
| Map localization | `src/core/localization/localization.cpp`, `lidar_loc/lidar_loc.cc` | Odometry prediction, voxelized NDT matching, accepted poses |
| Tiled maps | `src/core/maps/tiled_map*.{h,cc}` | Map index, loading, unloading, point cloud export |
| Input queue | `src/utils/async_message_process.h` | Ordered work, count/byte limits, overflow reporting, drain |
| Terminal status | `src/utils/console.{h,cc}` | TTY refresh, plain summaries, durable events and detailed diagnostic logs |
| Visualization | `src/ui/pangolin_window*.{h,cc}`, `ui_cloud.cc` | Render thread, viewport, clouds, trajectory, camera controls |

Paths in the localization row are relative to `src/core/localization/`. Source
headers use `.hpp` where present; use `rg --files src` to locate exact files.

The four estimator entry points start a terminal session before their system
objects and finish it after sensor/loop workers have stopped. A glog sink keeps
routine diagnostics in a per-session file while showing warnings/errors with
source-based repeat counts. Map-save events remain in scrollback. Status is
updated at 1 Hz on a capable TTY or every 10 seconds in plain output; verbose mode
uses ordinary glog terminal output. Metrics use a separate mutex from terminal
writes, with atomic input counters, so a slow display cannot hold their lock.
Rates are counts per steady-clock interval, not acquisition-clock frequency.
An ordinary wait for IMU coverage is an INFO diagnostic, not a synchronization
failure. The IMU initializer also normally returns without a deskewed scan;
only empty output after initialization warns. Timestamp rejection and
queue-overflow warnings remain intact.
On a TTY, a bounded line reader also coordinates direct ROS/library output with
redraws and writes its original bytes to `external.log`. It captures only file
descriptors attached to that terminal, preserving separately redirected stdout.
Shutdown restores descriptors and drains pending messages before the final
summary; fatal logging restores stderr before glog prints its crash trace.

## 2. Estimation and the two presets

The odometry frontend uses an iterated error-state Kalman filter with 23 error
degrees of freedom: position, orientation, LiDAR–IMU extrinsics, velocity, gyro
bias, acceleration bias, and a two-dimensional gravity direction. LiDAR residuals
match scan points to local planes. A representative residual is
`nᵀ (R_world_imu (R_imu_lidar p_lidar + t_imu_lidar) + t_world_imu) + d`.
The IMU predicts motion and enables scan deskewing; LiDAR updates correct pose.
Loop closure registers revisited keyframes and optimizes the map poses.

The verified surface graph uses a soft tilt observation per free keyframe.
It compares the LIO vertical direction rotated by the candidate pose with
world up, leaving yaw and translation free. Local motion, segment and
held-out surface checks still gate the update. This cannot establish place
identity when the two traversals lack shared geometry.

During sustained IMU loss a 140–250 ms scan interval can interrupt the normal
cadence. The heading search rechecks outage history in this case without
extending the velocity extrapolation window. For simultaneous gaps of 1–5 s
the sparse mapping path also tests small roll/pitch changes against the
previous map. A large turn after a simultaneous outage also triggers a bounded search
along the predicted chord. The scan must beat the propagated pose on both
the fitting and held-out rays. A rejected search leaves the state unchanged.
This recovery cannot reconstruct motion inside an unobserved interval.

For late revisits the bridge retries the rotation fit with higher damping
before rejecting a segment. A final joint retry raises both plane and anchor
weights. Rotation, strain, anchor residual, local motion and independent
segment checks still apply to every accepted correction.

Recovery scores only need the squared distance capped at the support radius
squared. The XYZ query visits the same cells and skips hit sorting. In the
sparse graph with verified revisits and gap coasting enabled and height
constraints disabled, a newly accepted loop may still have weak support.
For an unverified NDT score below 1, the graph triples the nominal standard
deviations if cumulative coasting spans at least 20 s and exceeds 10% of
the interval. Robust screening uses the original weights. After a weight
change the solver restarts from the estimates preceding that solve.

For decimated input (skip count at least two), compact detail selection
limits interpolation residuals at sampled LIO poses to 3 mrad in tilt and
15 mm in height. These bounds also apply to the unfinished export interval.
Interior detail views keep alternate 30 cm voxel centroids at all ranges.
Graph scans keep their original resolution. These local interpolation
bounds do not constrain global drift or guarantee surface alignment.

The XYZ voxel cache compares ordered nearest neighbours before expanding
them to point records. A new scan always refits its planes. An empty query
invalidates the previous support.

For M20, propagation integrates gyro and acceleration:
`p_dot = v`, `R_dot = R [omega - b_g]x`, `v_dot = R (a - b_a) + g`.

In adaptive field mapping with gap coasting and a LiDAR skip count of at
least two, the frontend records scan intervals longer than 0.45 s. A scan
that required IMU extrapolation can use a 0.175 m Cauchy loss only outside
LiDAR recovery and with no such interruption in the last 15–20 s keyframe
interval. Extrapolation must account for more than 60% of that interval.
After a continuous IMU outage of at least one second the threshold drops
to 50% until five seconds pass without coasting. All iterations of a scan
use the same gate. The residual and Jacobian receive the same square-root
weight. The existing 0.015 m mode retains priority.

In sparse LiDAR mapping mode, a 60–250 ms propagation interval during
an inertial gap can leave a moving scan distorted. A previous vertical
turn rate may bridge an unobserved rotation under the short-gap checks in
the frontend. Otherwise, when fewer than five IMU samples are present,
the frontend searches a bounded yaw increment using per-point acquisition
times and distances to the existing voxel map. With no IMU samples, it
also tests a small roll/pitch increment relative to the selected yaw.
Each map search fits one subset and requires improvement on alternating
held-out points of the same scan. The accepted increments seed the end
rotation and compensate relative point times before normal 3D estimation.
The subsets are correlated. Repetitive geometry, sparse overlap or a
moving platform can still yield a wrong local optimum and long-path drift.
The method does not assume a horizontal floor or a known return location.

When an IMU outage strands an eligible pending scan within 25 ms of the
last IMU packet, the newest LiDAR timestamp can demonstrate that the
pending scan has already waited at least 250 ms. This permits bounded
coasting without bypassing initialization, maximum outage or step checks.

For repeated IMU integration over one scan interval, the frontend caches the
starting rotation used by the SO(3) integration. The voxel search also
prefetches the hash slots for its existing ordered neighbourhood before
following collision chains. The search order and point selection are
unchanged.
Mid360's selected motion model keeps `p_dot = v` and gyro rotation but sets
`v_dot = 0`. Its translational Jacobian removes acceleration, orientation,
acceleration-bias, and gravity coupling consistently with that mean; the
acceleration-bias random-walk block is disabled while velocity uncertainty is
retained. LiDAR can still update velocity and translation in all three axes.
This model does not lock height or remove the need for IMU timestamps/gyro data.

| Effective setting | M20 Pro | Mid360 |
|---|---|---|
| File | `config/m20_pro.yaml` | `config/mid360.yaml` |
| LiDAR type | 3 / RoboSense PointCloud2 | 1 / Livox CustomMsg |
| Motion model | `inertial` | `constant_velocity` |
| IMU filtering | true | false |
| Point sampling | every 6th | every 4th |
| Blind distance | 0.5 m | 0.1 m |
| Scan / map voxel | 0.5 m / 0.5 m | 0.5 m / 0.5 m |
| LIO maximum iterations | 4 | 4 |
| Keyframe distance / angle | 2 m / 15° | 1 m / 10° |
| Extrinsic translation | `[0,0,0]` | `[0,0,0.28]` |
| Extrinsic rotation | identity | identity |
| Loop keyframe gap / minimum ID interval | 20 / 20 | 20 / 20 |
| Closest ID threshold / loop range | 20 / 60 m | 50 / 20 m |
| Loop NDT score threshold | 0.6 | 0.6 |
| Optimize on every keyframe | true | false |

Extrinsics use `p_imu = R_imu_lidar p_lidar + t_imu_lidar`. The Mid360 translation
belongs to the reference mounting, not the product specification. Calibrate a new
installation; do not change these values as a cosmetic reconstruction fix.

Both presets disable Anderson acceleration (`use_aa`), fixed-height loop priors,
2D localization projection, and g2p5 output. They enable loop closure and the 3D
viewer. Preserve the six pose degrees of freedom across slopes and multi-level
scenes. Global map tilt alone is not evidence that a height constraint is needed.

The recording presets keep `fasterlio.skip_lidar_num: 0`. New default onboard
runtime copies use `2` for both M20 and AGX: after initialization, every second
scan reaches voxel filtering, LiDAR correction and incremental mapping. IMU
prediction and deskewing still run on each scan before the skip decision. At
10 Hz input this gives approximately 5 Hz LiDAR corrections, independent of the
localization map-matching and RViz publication limits. The launcher preserves
existing runtime YAML and explicit `--config` sampling choices. Sensor calibration
is unchanged apart from the documented AGX internal-IMU transform.

### Loop rejection and retries

Miao's incremental path reuses vertex and Hessian-block allocation, but rebuilds
the active edge list on each initialization. Changing an edge's level must affect
both the cost and Hessian in subsequent solves; retaining the edge in the graph
does not make it active. All allocated Hessian blocks are cleared before each
linearization. The mapping backend marks outliers inactive, restores the estimates
from before that solve, and solves again before writing optimized keyframe poses.
This removes rejected constraints without retaining their free-gauge displacement.
It does not establish that every surviving loop is geometrically correct.

Successful loops retain the `loop_kf_gap` cooldown. Failed attempts instead use
`loop_retry_kf_gap` (default five new keyframes), bounding extra registration work
while allowing another attempt on approach to a revisit. Candidates still depend
on odometry proximity and NDT alignment. A stopped robot creates no new distance
keyframes, so waiting alone cannot force recognition.

Each NDT attempt reuses the current scan's four voxel levels across
historical targets. The cache dies at the end of the attempt. Target frames,
registration order and gates are unchanged. Revisit match wall time includes
background pacing. Wide decision residuals are the remaining translation after
integrating rotation, before distributing that translation along the path.

A map save writes two diagnostic CSV files after both queues have drained.
`keyframe_heights.csv` compares LIO, graph immediately before this save's
verification, and final graph heights on the same keyframes. The exported
index can include additional scans. `sensor_counts.csv` distinguishes callbacks
from worker entries. Online waits start just before enqueue (including any
publisher query), end at worker entry and exclude middleware and processing.
P99 is the nearest rank floored to milliseconds, saturated at 2000. Maximum
is uncapped. Matched publishers are sampled every ten LiDAR or 200 IMU callbacks,
including the first. Both LiDAR subscriptions share the LiDAR row. A peak over
one warrants checking the relay. Sampling cannot establish unique senders or
pre-callback loss. Offline and unavailable fields are blank. Keep the complete
map, runtime YAML, publisher counts and detailed logs together.

## 3. Sensor timing and synchronization

With the LibraryF adaptive input profile, `LF_EXPERIMENT_LATE_HISTORY`
retains one additional completed pose segment. A scan that ends at or
before the previous anchor can use this segment only within a 550 ms
lookback. Each point must fall in the chosen half-open interval (start,
end] and pass the existing local geometry checks. A supported scan needs
at least 60 such points and 20% support among tested points. The mapping
export may use those points. Filter time, graph constraints, raw headers
and published poses are never rewritten to accommodate these returns.

Pose lookup accepts an exact first sample, including when the queue contains
only that sample. Interpolation or extrapolation at a different time still
requires the existing history and time limits. This avoids rejecting the first
localization/PGO frame when scan-end odometry is already available at precisely
the requested timestamp.

The separate IMU prediction filter is seeded from the first initialized scan,
as it is after later LiDAR corrections. Until that seed exists its pose is not
available to DR consumers. Localization inserts the exact scan anchor before
its first match, then receives subsequent predictions through IMU callbacks.
Prediction advances from its own timestamp to the next native IMU timestamp.
After a correction it starts at scan end, avoiding a second integration of the
partial interval between the preceding IMU sample and scan end. This corrects
the separate DR predictor; the scan deskewing and LiDAR correction are unchanged.

`LaserMapping::SyncPackages()` buffers LiDAR and IMU independently. It computes
the scan end from the scan header plus the last retained point's relative time
(or the mean scan duration for sparse/short scans), waits until the latest IMU
timestamp covers that end, and consumes IMU samples through it. Deskewing sorts
points by relative time and propagates/interpolates motion to the scan-end frame.
The model needs temporal alignment of the measurements, not exact ROS message
pairing or simultaneous callback execution.

M20's PointCloud2 `timestamp` is absolute seconds. The preprocessor subtracts
the scan header and multiplies by 1000 to obtain milliseconds. Livox
`offset_time` is divided by 1,000,000 to obtain milliseconds; the scan header is
the time origin. `CustomMsg.timebase` is not substituted for a wrong header.
IMU uses `header.stamp`, angular velocity in rad/s, and acceleration in m/s².

Both streams must describe the same physical time base. There is no estimated
clock offset/drift or generic automatic synchronization service here. Integrated
sensor timestamps can satisfy this without a separate hardware trigger. Sensors
on independent clocks need a verified common clock or timestamp correction in
their driver/time source. Synchronizing host arrival times or publishing `/clock`
does not correct wrong acquisition times. Playback rate changes scheduling while
leaving stored sensor timestamps intact.

Rejecting a backwards LiDAR header must preserve cloud/time queue pairing.
Office and Library F contain 53 and 191 such headers respectively. Count received
messages separately from processed scans. Online localization also retries a
waiting LiDAR scan when IMU arrives; map matching uses the actual LIO scan-end
timestamp rather than a substituted callback timestamp.

### Optional mapping input recording

`--record_bag` snapshots synchronized input groups immediately before the shared
IMU/deskew path. Point selection and range filtering have already run, while
deskewing, voxel filtering, LiDAR corrections and keyframe creation remain part
of replay. Capture must copy values before `ImuProcess` sorts and modifies the
input cloud. Initialization and correction-skipped scans are necessary inputs.
Future/unpaired samples and IMUs used only by the separate display predictor are
not included. This avoids a second subscriber with a different DDS loss pattern.

`SlamInput` stores float XYZ/intensity arrays, double point offsets and IMU values,
exact scan bounds, format version and sequence ID. The ordinary SQLite/CDR bag
has one synchronized-group message per consumed scan. Its timestamp is scan end,
increased by one nanosecond only when needed to preserve sequence ordering; the
native double acquisition times inside the message remain unchanged. Debug replay
uses those values and groups through `RunSynchronized`, without running point
selection or synchronization a second time. It is an offline mapping input format,
not a replacement for a raw driver bag or a reproduction of thread scheduling.

An independent disk thread serializes/writes a bounded queue with a 64 MiB input
budget, including the in-flight group. The ROS bag writer's additional cache is
disabled. Serialization, SQLite and OS buffers add memory beyond that budget.
The producer never waits on storage. Overflow or a write failure stops recording
explicitly while SLAM continues; there is no eviction, compression or adaptive
downsampling. `recording.yaml` remains unfinished until shutdown drains accepted
inputs and finalizes the bag. Consumed/written counts establish recorder coverage,
not completeness of upstream transport. Session logs retain transport failures.
The saved runtime YAML and `--replay_recording` command are described in the README.

## 4. Map localization

Dynamic map files are optional and read only when their loading flag is enabled.
An absent dynamic tile initializes an empty in-memory layer, including after
unloading/revisiting. Static tiles and unreadable enabled dynamic files fail
explicitly. A failed PCD read never marks a tile successfully loaded.

Native sensor preprocessing feeds odometry in localization too. Each completed
LIO update feeds local motion/pose-graph prediction; sensor timestamps throttle
map matching to `lidar_loc.max_frequency: 5.0`. The source cloud is voxelized to
0.5 m before map registration. This is independent of the incoming scan rate.

Fine NDT uses 1 m cells, transformation epsilon 0.01, step 0.1, and 20 iterations.
Coarse recovery uses 5 m cells, epsilon 0.05, step 0.5, and 20 iterations. Both use
four OpenMP threads. First-pose initialization tries the saved map pose before
broader yaw search; broad search is limited to once per two sensor seconds.
Minimum initialization confidence is 1.8; tracking defaults to 1.0. The NDT score
is a registration diagnostic, not a probability or ground-truth accuracy measure.

Registration must converge with finite pose/score and adequate confidence.
Unsuccessful matches are logged and excluded from the TUM export. Loading new
tiles updates the NDT target synchronously so a match cannot silently use the
old region. Static tiles outside the unload radius are released and can reload
on revisit (`load_map_size: 2`, `unload_map_size: 4`).

Reference maps remain read-only: dynamic loading/updating/saving is disabled in
both presets. The optional trajectory is replaced on start and flushed on clean
shutdown. Its rows are `timestamp x y z qx qy qz qw` for valid map matches.
Online pose output uses `/lightning/pose`, with `map` → `base_link` TF.
`/initialpose` accepts a map-frame pose guess; the estimator stays 3D afterward.

### 4.1 Optional global initialization

The LibraryF localization profile enables `LF_EXPERIMENT_STARTUP_NDT`
on the separate candidate matcher. Only the fine NDT target is needed
there. Reuse it while the static tile set is unchanged, rebuilding on
tile changes, a missing target or dynamic cloud loading. The live matcher
still builds its normal tracking structures. Candidate alignment,
competition, multi-frame confirmation and current-scan verification
remain active. The launch profile limits OpenMP teams to two threads
and requests passive waiting to reduce contention with sensor callbacks.

The optional LibraryF `--resident-map` flag expands the Manhattan tile
load/unload radii from 2/4 to 8/9 in the localization run copy only.
Keeping the same static tiles loaded reduces target rebuilds at grid
crossings. The loader still uses the estimated grid, so travel outside
the map can change the tile set. The preflight limits this mode to 16
tiles, 2.2 million tile points and a bounding box with a combined X and
Y span of at most eight cells. These checks do not guarantee available
RAM. Compare peak RSS, startup, tracking and pose delivery gaps on the
target before adopting it. Dynamic maps and custom radii are excluded.

`--global_init` selects place recognition before ordinary localization. Mapping
writes `places.bin` from its retained keyframe scans and the same poses used to
assemble `global.pcd`. The 20-ring, 60-sector descriptors store maximum local
height within 80 m, after 0.5 m voxelization. Circular sector shifts propose
heading; saved keyframe poses propose position, roll and pitch. NDT then refines
all six pose components. This is not an exhaustive search of arbitrary sensor
roll and pitch.

Descriptor similarity normalizes each populated sector and divides by the union
of populated sectors. Dividing only by their intersection can give a strong
score to a small accidental overlap. The deciding search checks up to ten
spatially distinct proposals with full-3D NDT. Earlier votes can stop after
testing at least two places if the descriptor leader scores at least 0.8
and refines with confidence at least 2.4, no refined rival reaches 85% of
that confidence and the next distinct descriptor falls below 95% of the
leader. This heuristic can miss a weak-descriptor rival on a provisional
vote. A provisional search can also discard the entire vote after
two probes if a fit of at least 2.2 has a spatially distinct rival at
90% or more of its confidence. With no fit at 2.2 after four probes,
discard the vote if the next descriptor falls below 95% of the lead.
A discarded view cannot confirm a place. After the 1.6 s retry interval
expires, restore full search until another retry interval starts or the
state resets. The deciding vote always uses the full search. This may
delay initialization when the correct place ranks low.
The decision to run the full search is captured before scheduling
the worker. Set `LF_EXPERIMENT_FULL_PROPOSALS=1` to compare against the
full search at every vote and unset it to restore the default. A candidate needs descriptor score
at least 0.55 and NDT confidence at least 2.2 (also respecting the configured NDT
initialization threshold). A competing accepted pose at least 3 m or 20 degrees
away with at least 90% of its NDT score rejects the result. These are rejection
heuristics, not a proof of globally unique alignment.

Each of three successive candidates must agree with both the first and previous
pose propagated by scan-end LiDAR odometry (less than 1 m and 10 degrees).
An inconsistent pose starts a fresh sequence. Discard nonfinite, duplicate,
backwards, future or more than 4 s old observations. Start over if the complete
sequence spans more than 4 sensor seconds, even with short consecutive gaps.
Poll the worker before submitting a new query. Normally allow 0.5 sensor
seconds between queries until the first vote, then 0.35 s. An invalid search
result clears the votes and permits retries at 0.18 s intervals for 1.6 s.
There is a 2 s cooldown at normal cadence before another burst can start.
A time reset cancels the burst. The required count and pose gates do not change.
Online search uses
one worker, one owned scan, a separate map matcher and at most one outstanding
result. It does not queue every scan for recognition. The result is propagated
from its original scan using LiDAR-frame odometry and revalidated on the current
scan before publication. Offline search is synchronous for reproducibility.
Manual initial poses override search; global mode cannot fall back to the map
origin. Its extra matcher/index are released after initialization or a manual
override once the worker finishes. Candidate refinement does not accumulate the
ordinary initializer's failed-pose history or announce tracking success.
Shutdown joins the worker before releasing its data.

The versioned binary index contains explicit scalar fields, an endian marker,
validated poses/descriptors and an FNV-1a fingerprint of `global.pcd` to detect
accidentally mixed maps. It supports up to 20,000 keyframes; mapping beyond this
still exports its map but reports that no place index was written. Old maps remain
usable through the original/manual initialization. Index loading checks size,
version, finite values and the cloud fingerprint; the fingerprint is not a
security signature. Index construction does not alter map points or calibration.

The existing IMU initializer estimates gyro bias from its initial sample mean.
Starting during a turn can therefore corrupt local odometry even when place
recognition finds the correct region. Initialize while stationary; do not loosen
temporal agreement thresholds to hide this failure. Repeated structures and
inconsistent revisits can also yield alternative map fits. Evaluate initial-pose
correctness separately from NDT convergence, tracking coverage and clean exit.

## 5. DDS and bounded input memory

Both presets use BEST_EFFORT. ROS callbacks enqueue sensor work; scan matching
runs on a separate ordered worker, so expensive estimation does not block the
subscription callback. A RELIABLE publisher can match a BEST_EFFORT subscriber;
the reverse reliability pairing cannot match. See
[ROS QoS compatibility](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html#qos-compatibilities).

| Layer | Limit / policy |
|---|---|
| DDS LiDAR history | KeepLast 16 |
| DDS IMU history | KeepLast 1000 |
| Application work queue | 4096 messages and 128 MiB estimated payload, plus one in flight |
| LIO synchronization | 32 paired clouds/timestamps, 2000 IMU samples |
| Fast DDS SHM | 64 MiB per participant; max message 8 MiB; 4096 descriptors |
| Fast DDS UDP | Requested send/receive buffers 4 MiB each; OS may limit them |

Queue weight estimates include raw cloud storage and a small header allowance.
The worker pops one item at a time; it does not retain an entire drained batch
while new work accumulates. Overflow drops the oldest queued messages and logs
`queue overflow`; shutdown drains queued work. These are explicit memory bounds,
not guarantees against data loss or a total process cap. Loop-closure keyframes
are retained rather than evicted as arbitrary sensor messages.

M20 serialized scans reach about 4,096,835 bytes in the reference recordings.
Fast DDS 2.6's default 512 KiB SHM segment is too small; the enlarged segment
fixed the severe local transport loss seen with large clouds. Segment size is
per participant, not per scan. Apply it to publisher and subscriber, restart
existing processes, and retain the driver's own workspace. See
[Fast DDS SHM sizing](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html).
Local SHM tests establish neither reliable best-effort delivery nor cross-host
UDP/physical-driver performance.

## 6. Build, runtime resources, and viewer lifecycle

`scripts/build.sh` extracts Pangolin from the bundled zip, disables examples,
tools, Python, and OpenEXR support, installs to `.deps`, and uses colcon to build
the package. The scripts accept Foxy and Humble and select ROS apt packages using
`ROS_DISTRO`. CMake records the build's distribution in the installed package;
`setup.bash` loads its colcon underlay, the local install, and Pangolin libraries,
and rejects a conflicting already-sourced ROS distribution.
It defaults to Fast DDS/the supplied profile, `OMP_NUM_THREADS=4`,
`OMP_WAIT_POLICY=PASSIVE`, `OPENBLAS_NUM_THREADS=1`, and `PANGOLIN_WINDOW_URI=x11://`.
Explicit environment overrides are preserved.

Every application creates a four-way `tbb::global_control` limit for parallel
point processing. NDT separately requests four OpenMP workers. ROS, loop closure,
and visualization have additional threads, so four is not the process's total
thread count. Passive OpenMP waiting reduces idle worker contention. See
[OpenMP waiting policy](https://www.openmp.org/spec-html/5.0/openmpse55.html) and
[oneTBB global control](https://uxlfoundation.github.io/oneTBB/main/specification/source/task_scheduler/scheduling_controls/global_control_cls.html).

The x86 tests used software OpenGL; display-server memory and graphics-thread
cost are not included in application RSS. Start native RK3588 validation with
`scripts/build_robot.sh`, normal sensor rate, and a representative long route.
Disable the viewer for headless operation. Lower map-match frequency if necessary, then check
tracking quality. Changing sampling/voxels requires reconstruction regression
checks. Increasing queues cannot fix sustained compute overload.

Pangolin initializes its viewport before rendering. Keyframe display clouds are
cached/sampled; OpenGL buffers are destroyed on the render thread. Verify actual
map/trajectory pixels, camera rotation, zoom, and Follow. A blank nested X server
window is not a valid visualization test. Offline processing closes the viewer
after export/completion; online shutdown follows Ctrl+C after explicit saving.

The optional `--rviz` flag on either online application creates the publisher in
`src/wrapper/online_visualization.cc`. It publishes a deskewed current scan and
its matching LiDAR pose at up to 5 Hz, plus a retained session path at 1 Hz, without
publishing map clouds. `config/onboard.rviz` selects those three displays. The
existing localization pose/TF output and all estimator settings are unchanged.
The public onboard sections describe SSH X11 forwarding; detailed maintenance
constraints are in `AGENTS.md`.

## 7. Map-save contract

Both global-map voxel exporters set the synthetic centroid timestamp to zero.
PCL does not populate the custom firing-time field. A centroid may combine
several scans, so it cannot represent an individual return time. The convention
applies only to the downsampled map, before tiling and fingerprinting. It leaves
raw scans, deskew times, pose times and keyframes untouched. Keep the saved
index with its original map, as a new export can have a different fingerprint.

Point-cloud filtering shares one helper. Ordinary clouds retain PCL's filtering
path; clouds whose grid would overflow PCL's signed 32-bit indices use sorted
sparse 64-bit coordinate tuples and the same centroid calculation instead.
This preserves leaf size while keeping memory proportional to input points,
including fine loop-closure submaps and large map exports. Non-finite points are
reported and excluded; invalid leaf sizes or coordinates outside the supported
64-bit range fail explicitly. No filtering fallback changes estimator poses,
calibration, or the requested spatial resolution.

Offline mapping saves to `--map_path` at normal bag completion. Online mapping
uses `/lightning/save_map` (`lightning/srv/SaveMap`) with `map_id`, relative to the
mapping node's `data/` directory. Wait for the service response before stopping
the node; queued loop closures must finish before export. A nonempty destination
is never silently overwritten.

| Save response | Meaning |
|---|---|
| 0 | Success |
| 2 | Invalid map ID or path exception |
| 3 | No map data, nonempty destination, or export failure |

The full directory comprises `global.pcd`, `index.txt` (tile index and starting
pose), numbered PCD tiles, and `places.bin` for global initialization. The onboard
launcher also saves `map_view.json` when it captures a stable startup gravity
reference. Copy/rename the complete directory for deployment, retaining both
sidecars when present. Older maps can omit them: ordinary/manual localization
uses the tiles, and saved-map viewing retains the original frame. Localization
cannot load a standalone global PCD as a complete tiled map.

<a id="libraryf-adaptation"></a>
### LibraryF resource controls and parallel walls

The M20 LibraryF wrapper enables these controls. Keep the sensor presets unchanged.
For other sensors, use their normal workflow. The packed input reader accepts only
a little-endian single row with the six checked fields at the expected offsets
and exactly 26 bytes per return. Other layouts use the PCL conversion path.

- During online localization, the worker checks the queued message count
  and payload before each scan. A valid match allows immediate entry at
  240 messages or 12 MiB (level 1), and 550 or 32 MiB (level 2).
  Leaving level 2 requires 3 consecutive callbacks below both 300 messages
  and 16 MiB. Leaving level 1 requires 6 below both 80 messages and 4 MiB.
  A failed match cancels the limits on the next callback. Stride targets
  are 3,500 and 1,800 returns on scans above 10,000 points. Matching has
  minimum intervals of 0.30 and 0.50 s subject to the configured limit.
  Watch the 'Localization budget level' log and the motion between matches.
  For healthy tracking on non-near-field input with coarse voxels, if fewer
  than 10 percent of returns survive, try 0.20 m before 0.10 m. The finer
  fallback still applies if this retains fewer than 512 points or fewer
  than one tenth of the input (integer division). This can change poses.
- On the default dense M20 mapping path, two consecutive coarse scans
  with opposing walls, or two with 512 to 2,047 retained points, can
  select stride 3 before the first insertion. The map stays at 0.30 m in
  both cases. Filter scans at 0.30 m for confirmed opposing walls and
  0.27 m for low support without confirmed walls. In the latter case,
  switch to unfiltered IMU data and clock-based deskew for subsequent
  scans to limit filter lag. This may increase sensitivity to noisy IMU
  readings. Latch this decision across re-filtering. Low support alone does not label a wall.
  The denser startup mode stays in place and can add an early keyframe
  after a stationary start. Check the 'confirmed before map insertion' log.
- For low support or opposing walls detected at startup, outside of
  near-field mode, center the neighbors and use the longest covariance column cross
  product for the normal. Reject lengths at or below 0.02 times the squared
  trace, and reject a plane if any distance exceeds 25 mm. Apply a Cauchy
  square-root weight at 15 mm to both the residual and its Jacobian.
  Add a keyframe when displacement exceeds 0.25 m, rotation exceeds
  0.04 rad and their product exceeds 0.08 m rad. This bounds chord error
  approximately for a circular turn. For the first four graph intervals
  in mapping, keep a measured scan if travel exceeds 4 cm, the interval is
  at least 0.3 s and the norm of the change in velocity times the interval
  exceeds 0.16 m. This estimates a 2 cm interpolation error under constant
  acceleration. A stop followed by motion can violate that assumption.
  This extra startup check is disabled in localization.
  Irregular surfaces may lose support
  and extra keyframes can increase memory and peak position errors.
- During near-field mapping, keep a graph node after 0.49 s if travel
  exceeds 5 cm or rotation exceeds 0.04 rad. If tilt alone selects no
  detail scan in an interval longer than 0.25 s, recursively split at
  a recorded scan near the middle. No pose is synthesized. Missing input
  still leaves gaps. Additional scans increase storage and graph work.
- Later, three consecutive deskewed scans with opposing walls enable the
  wall flag. Eight misses clear it. This caps the scan voxel size at
  0.30 m while active, preserving the existing map resolution. Watch
  'Wall tracking active'. A current or recent wall flag or a flagged loop
  anchor requires at least 2 m of re-approach for candidates beyond 6 m.
  Apply the same gate across a pair of adjacent wall-marked keyframes
  even when both endpoints lie in open space. Check distances in 3D
  before graph optimization. Large drift may hide a genuine return.
  Repetitive geometry and drift can still cause missed or false loops.
  This heuristic does not measure all forms of geometric degeneracy.
- KNN workers reuse scratch storage for blocks of 32 points. Late scans
  use batches of 128 read-only queries and merge in return order. The
  original support and time gates still apply. Mapping retains all hits.
  Localization only needs a boolean and can stop scheduling work once
  at least `max(60, ceil(input_points / 5))` hits are confirmed. The
  eventual tested count cannot exceed the input count, even if every
  remaining point is in the time bracket. In that case `guaranteed=1`
  indicates lower bounds for support counts. Count buffered scans and
  accepted scans separately from regular LIO updates.
- Neighbor matches reference points only for the lifetime of the immutable
  query generation. Reuse the seven NDT offsets and compute point
  derivatives once across matched voxels. Structure grids switch to
  sparse heads for large or sparsely populated bounding boxes. The
  single-worker localization launcher uses the same glibc buffer policy
  as mapping (2 MiB mmap threshold, 4 MiB trim threshold). This can
  increase retained memory. Check RSS and wall gaps on the target.
- Keyframes store XYZI and deskewed point times without PCL padding.
  Centroid times are zero. Reader clouds are independent. Byte planes use
  blocks of 256 points. With zstd available, each worker reuses contexts
  for inputs up to 512 KiB and uses one-shot calls above that. Compression
  is kept only if smaller. Grid projection shares a decode for its plane
  and raster passes. Large or unusual clouds may still cost more CPU.
  Check LF_ZSTD_INCLUDE and LF_ZSTD_LIBRARY in the CMake cache. Without
  zstd the packed fallback remains available.
- Store accepted late clouds with the same timed point packing as the
  other keyframes. Retain the live anchor so graph corrections still apply
  at export. Release each sorted row after copying it. With upper-return
  reservation enabled, request a glibc heap trim before filling the output.
  The allocator may keep some freed pages resident.
- In isolated playback, require ten successive 100 ms checks with one
  publisher for each input. Renew a monotonic timestamp in an atomic file
  while waiting. The controller requires two seconds in the same matching
  epoch and rechecks freshness after the pause query. Reject heartbeats
  older than 500 ms. DDS can still drop messages after resume.

#### Mapping costs and deployment checks

- During each immutable IEKF update, reuse occupied cell addresses in the
  original stencil order. Invalidate on a changed query cell or map generation
  and clear before insertion. Recompute distances, selection and residuals
  for each pose. Reuse a plane only with the same ordered XYZ inputs.
  The linear-probing index checks the full signed voxel coordinate and
  retains the LRU list. Eviction closes the probe chain by backward shifting.
- Only mapping launched with the LibraryF runtime sets glibc's mmap and trim
  thresholds to 2 MiB and 4 MiB respectively. This reduces repeated page faults
  on scan buffers at the cost of retaining some free memory. It sets no RSS
  ceiling. Localization retains the 128 KiB trim threshold.
- Set `LIBRARYF_TARGET_ARCH=arm64` when building on the robot. The deployment
  helper rejects a mismatched host before dependency checks, then checks the
  installed ELF files, interfaces and dynamic links. It does not cross-compile.
  Include versioned shared objects and flag multiple TBB ABI majors in
  each loader tree. LIBRARYF_STRICT_TBB=1 makes this a deployment error.
  The native build uses the smaller of available host and visible cgroup memory,
  reserves 2 GiB and defaults to at most four compiler jobs. Use a clean source
  directory for each architecture and ROS distribution.

### Experimental recovery for interrupted inertial input and late revisits

During IMU gaps the short-term predictor bounds large roll/pitch extrapolation
while retaining yaw. A scan-based yaw update during a fast turn requires
independent support and revalidation after limiting angular acceleration.
With adaptive mapping and sparse corrections, a short inertial gap can
hide a turn even when the reported gyro increment is small. For a span
of 0.25 to less than 0.40 seconds with fewer than 100 IMU readings per
second, also try the scan-based search from a near-zero prediction.
Search up to 15 steps of 0.035 rad in either direction against the map
before insertion. Select a hypothesis on one subset of rays and check
the improvement on a disjoint subset. If the strongest coarse score
lies at either edge, its peak is unbounded on one side. Reuse the best
score inside the original eight steps, refine that proposal and require
gains above seven and six on the respective ray sets. Reject a second
boundary maximum. This is a local heading seed. It does not establish
a global fix after an extended loss of both sensors.

A long simultaneous outage can make a near-right-angle match on a
single wall score well on both subsets. When this broad search suggests
an absolute heading increment over 1.2 rad, and innovation exceeds
0.6 rad, require arc confirmation or a compatible inertial turn hint
(at least 12 IMU readings and disagreement below 0.25 rad). Otherwise
log the veto and retain the existing prediction for scan matching.
This guard can reject a real sharp turn when the IMU is also missing.
It does not identify the global location or establish that tracking
has recovered. Test sharp turns and repeated corridors on unseen runs.

Keep raw filter height, gravity odometry and graph-adjusted keyframes
separate. A trial roll/pitch prior failed under mixed sensor loss and was
removed. The raw estimator remains free to move in three dimensions.

Keyframes track the accumulated duration of LiDAR intervals longer than 0.45 s.
For long inertial outages, try the unoptimized LIO trajectory for wide revisit
matching only when long LiDAR gaps occupy less than 15% of the interval.
Fall back to the optimized poses if that match fails verification.

For a late revisit, solve the connected trailing poses in a separate optimizer.
Check the candidate against anchors, local motion and previously verified
surfaces. Fit a height profile with a held-out check and keep a rigid fallback.
A second robust solve can adjust height, roll and pitch across the graph.
Anchor the first pose. Penalize absolute height and tilt changes with
information 2 and 700 respectively. Constrain adjacent poses by motion
and plane consistency so earlier overlaps can share the correction.
Apply and validate the same solution without a distance taper. Use local and cross-visit training planes in
this solve, preserving the two directions and split weights of symmetric
matches. The cross-visit planes constrain drift even on sloped surfaces.
The relative information multipliers are 30 for local and 100 for cross-visit
planes, with 660 total information per group of terrain matches. These are
empirical weights. Check the held-out residual twice, first with
fixed correspondences and then after projecting the corrected scans again.
Require retention of at least 95% of the held-out observation count and lower
mean absolute error after reprojection. Rejecting this refinement preserves
the preceding verified poses. All corrections act on poses before map export.

These checks measure internal consistency. They cannot establish absolute
accuracy, identify every false match or prove agreement where scans share
no surface. The gap thresholds and the support checks need testing on new
routes, especially on ramps, multilevel structures and simultaneous outages.

### v1.62.0-rc1 local candidate

- During a sustained healthy run, use a bounded gravity-direction observation in the iterative filter. Reduce support after a gap and weight tilt using the direction of travel. There is no absolute elevation target. Evaluate raw front-end poses separately from the gravity diagnostic and the optimized graph.
- After a dropout or sustained mismatch, verify registration against a frozen set of recent keyframes. A large alternative must win on held-out points and across three scans before changing the pose and rotating velocity. This is a bounded local recovery search. It cannot identify an arbitrary global location or certify that repeated structures are unique.
- Separate rolling voxel support from durable keyframe updates. Quarantine weak alignments and keep the frozen reference independent of live updates. This may delay recovery when the vehicle leaves the reference view.
- Build a map in a private sibling directory and publish it by rename after validating required outputs. Use a new destination for every save. Existing nonempty maps and symlink destinations are refused. Exception paths remove the private staging tree. A process kill or power loss can leave an unpublished staging directory. This provides no power-loss durability guarantee.

### v1.62.0-rc2 local candidate

- Maintain up to 224 recent motion anchors per mapper for gap prediction and IMU coverage estimates. Each contains a timestamp, orientation, translation and cumulative IMU coast duration. Suppressing graph writes no longer silently changes the prediction baseline for the next gap. Clear the anchor buffer on reset and reseed after a confirmed historical correction. These transient estimates have no point clouds and never enter a map file.
