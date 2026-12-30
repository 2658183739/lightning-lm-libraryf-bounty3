"""Test-only fault injection and checksums. Never link this in the deployed library."""
def instrument(src, unit):
    if unit != 'rel':return src
    def sub(a,b):
        nonlocal src
        assert src.count(a)==1,a
        src=src.replace(a,b)
    sub("if (initial || local.tracked % 50 == 0)",'''LOG(INFO) << "RecoveryTurn " << std::setprecision(16) << lidar_end_time_
                              << " " << local.tracked << " " << s.rot_.unit_quaternion().coeffs().transpose();
                    if (true)''')
    sub('    if (rays.size() >= 160) {', '''    if (proving && std::getenv("LF_PROOF_FAULT")) {
        for (auto &point : rays) point.z() += 1.50f;
        LOG(INFO) << "RecoveryLayer fault proof";
    }
    if (rays.size() >= 160) {''')
    sub('        const SE3 other = p->GetOptPose() * p->GetLIOPose().inverse();','''        SE3 other = p->GetOptPose() * p->GetLIOPose().inverse();
        if (std::getenv("LF_ANCHOR_FAULT")) {
            other.translation().x() += 1.25;
            LOG(INFO) << "RecoveryLayer fault anchor";
        }''')
    sub('void LaserMapping::ReleaseRecoveryLayer() {','''// Diagnostic build only. Process every populated cell in order, then every raw keyframe.
template <class Grid, class Frames>
void VerifyFrozenHistory(const Grid& grid, const Frames& frames, size_t n, const char *when) {
    uint64_t digest = 14695981039346656037ULL;
    size_t points = 0;
    auto mix = [&](const auto& x) {
        auto b = reinterpret_cast<const unsigned char*>(&x);
        for (size_t i=0; i<sizeof(x); ++i) {
            digest ^= b[i];
            digest *= 1099511628211ULL;
        }
    };
    auto xyz = [&](const auto& p) { mix(p.x); mix(p.y); mix(p.z); ++points; };
    grid.VisitCells([&](const auto &key,const auto& node) {
        for (int j=0; j<3; ++j) mix(key[j]);
        mix(node.Size());
        for (size_t j=0; j<node.Size(); ++j) xyz(node.GetPoint(j));
    });
    auto index = digest;
    auto num = points;
    for (size_t j=0; j<n; ++j) {
        const auto &frame = frames.at(j);
        const auto pose = frame->GetLIOPose().matrix();
        for (int k=0; k<16; ++k) mix(pose.data()[k]);
        const auto scan = frame->GetCloud();
        if (scan) {
            mix(scan->size());
            for (const auto &p : scan->points) xyz(p);
        }
    }
    LOG(INFO) << "RecoveryLayer frozen " << when << " " << num << " " << points - num << " " << index << " " << digest;
}

void LaserMapping::ReleaseRecoveryLayer() {''')
    sub('    LOG(INFO) << "RecoveryLayer discard "', '''    VerifyFrozenHistory(*ivox_, all_keyframes_, r.prefix, "close");
    LOG(INFO) << "RecoveryLayer discard "''')
    sub('            r.version = ivox_->Generation();','''            r.version = ivox_->Generation();
            VerifyFrozenHistory(*ivox_, all_keyframes_, r.prefix, "open");''')
    return src
