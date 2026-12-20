"""Generate an optional Fast DDS profile just for the workstation player."""
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

NS = "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"
MIB = 1024 * 1024


def write_profile(source, output, size, free_bytes):
    if size not in ("128", "256", "512"):
        raise ValueError("LIBRARYF_PLAYER_SHM_MIB must be 128, 256 or 512 (unset for default)")
    # Allow for local observers, service clients and the mapper. This is a
    # preflight check, not a reservation against other processes.
    if free_bytes < (int(size) + 256) * MIB:
        raise ValueError("Insufficient free space on /dev/shm for replay and 256 MiB headroom")
    tree = ET.parse(source)
    descriptors = tree.findall("./f:transport_descriptors/f:transport_descriptor", {"f": NS})
    targets = [d for d in descriptors if d.findtext("{%s}transport_id" % NS) == "lidar_shm"]
    if len(targets) != 1 or targets[0].findtext("{%s}type" % NS) != "SHM":
        raise ValueError("Expected one lidar_shm transport")
    sizes = targets[0].findall("{%s}segment_size" % NS)
    if len(sizes) != 1 or sizes[0].text != str(64 * MIB):
        raise ValueError("Unexpected base Fast DDS segment size")
    sizes[0].text = str(int(size) * MIB)
    ET.register_namespace("", NS)
    with Path(output).open("xb") as stream:
        tree.write(stream, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    write_profile(*sys.argv[1:], free_bytes=shutil.disk_usage("/dev/shm").free)
