#include "common/keyframe.h"

#include <algorithm>
#include <memory>
#include <cstring>
#include <type_traits>
#include <utility>
#include <stdexcept>
#ifdef LF_HAVE_ZSTD
#include <zstd.h>
#endif

namespace lightning {

#ifdef LF_HAVE_ZSTD
namespace {
// Only the single synchronous codec call borrows a context. Larger frames
// use the one-shot API so an exceptional scan cannot pin a large workspace.
constexpr size_t kReuseLimit = 512 * 1024;
size_t Compress(unsigned char* dst, size_t capacity, const unsigned char* src, size_t size) {
    if (size <= kReuseLimit) {
        thread_local std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> ctx(ZSTD_createCCtx(), ZSTD_freeCCtx);
        if (ctx) return ZSTD_compressCCtx(ctx.get(), dst, capacity, src, size, 1);
    }
    return ZSTD_compress(dst, capacity, src, size, 1);
}
size_t Decode(unsigned char* dst, size_t size, const unsigned char* src, size_t length) {
    if (size <= kReuseLimit) {
        thread_local std::unique_ptr<ZSTD_DCtx, decltype(&ZSTD_freeDCtx)> ctx(ZSTD_createDCtx(), ZSTD_freeDCtx);
        if (ctx) return ZSTD_decompressDCtx(ctx.get(), dst, size, src, length);
    }
    return ZSTD_decompress(dst, size, src, length);
}
}  // namespace
#endif

// PCL's aligned PointXYZIT includes padding. Store exact coordinates/intensity
// in acquisition order. Only deskewed returns have meaningful per-point times.
struct Keyframe::Archive {
    PointCloudType metadata;
    size_t count;
    bool timed;
    std::vector<unsigned char> bytes;
    size_t Size() const { return count * (4 * sizeof(float) + (timed ? sizeof(double) : 0)); }

    // Byte planes group similar exponents and repeated intensity/time bytes.
    // No numerical conversions or point quantization, even for timestamps.
    template<class T, class Buffer, class Field>
    void Transfer(Buffer& buffer, size_t begin, size_t end, size_t offset, Field field) const {
        for (size_t i = begin; i < end; ++i) {
            unsigned char raw[sizeof(T)];
            if constexpr (!std::is_const_v<Buffer>) std::memcpy(raw, &field(i), sizeof(T));
            for (size_t j = 0; j < sizeof(T); ++j) {
                auto& byte = buffer[(offset + j) * count + i];
                if constexpr (std::is_const_v<Buffer>) raw[j] = byte;
                else byte = raw[j];
            }
            if constexpr (std::is_const_v<Buffer>) std::memcpy(&field(i), raw, sizeof(T));
        }
    }

    template<class Buffer, class Cloud>
    void Fields(Buffer& buffer, Cloud& cloud) const {
        // Fit the strided point records in L1 across the component passes.
        for (size_t begin = 0; begin < count; begin += 256) {
            const size_t end = std::min(count, begin + 256);
            Transfer<float>(buffer, begin, end, 0, [&](size_t i) -> auto& { return cloud[i].x; });
            Transfer<float>(buffer, begin, end, 4, [&](size_t i) -> auto& { return cloud[i].y; });
            Transfer<float>(buffer, begin, end, 8, [&](size_t i) -> auto& { return cloud[i].z; });
            Transfer<float>(buffer, begin, end, 12, [&](size_t i) -> auto& { return cloud[i].intensity; });
            if (timed) Transfer<double>(buffer, begin, end, 16, [&](size_t i) -> auto& { return cloud[i].timestamp; });
        }
    }

    Archive(const PointCloudType& cloud, bool keep_time)
        : count(cloud.size()), timed(keep_time), bytes(Size()) {
        static_assert(sizeof(float) == 4 && sizeof(double) == 8);
        metadata.header = cloud.header;
        metadata.sensor_origin_ = cloud.sensor_origin_;
        metadata.sensor_orientation_ = cloud.sensor_orientation_;
        metadata.is_dense = cloud.is_dense;
        metadata.width = cloud.width;
        metadata.height = cloud.height;
        Fields(bytes, cloud);
#ifdef LF_HAVE_ZSTD
        if (bytes.size() >= 1024) {
            std::vector<unsigned char> tmp(ZSTD_compressBound(Size()));
            const auto n = Compress(tmp.data(), tmp.size(), bytes.data(), Size());
            if (!ZSTD_isError(n) && n < Size()) {
                std::vector<unsigned char>(tmp.begin(), tmp.begin() + n).swap(bytes);
            }
        }
#endif
    }

    void Read(PointCloudType& cloud) const {
        cloud.points.resize(count);
        for (auto& p : cloud) {
            p.data[3] = 1.f;
            if (!timed) p.timestamp = 0.;
        }
#ifdef LF_HAVE_ZSTD
        if (bytes.size() < Size()) {
            std::vector<unsigned char> decoded(Size());
            if (Decode(decoded.data(), Size(), bytes.data(), bytes.size()) != Size())
                throw std::runtime_error("Corrupt keyframe snapshot");
            Fields(std::as_const(decoded), cloud);
            return;
        }
#endif
        Fields(bytes, cloud);
    }
};

Keyframe::Keyframe(unsigned long id, const CloudPtr& cloud, NavState state, Storage storage, bool parallel_walls)
    : Keyframe(id, cloud, state) {
    parallel_walls_ = parallel_walls;
    if (cloud && storage != Storage::Native) {
        archive_ = std::make_shared<Archive>(*cloud, storage == Storage::Deskewed);
        cloud_.reset();
    }
}

CloudPtr Keyframe::GetCloud() const {
    if (!archive_) return cloud_;
    CloudPtr result(new PointCloudType(archive_->metadata));
    archive_->Read(*result);
    return result;
}

Keyframe::Ptr Keyframe::ExportView(unsigned long id) {
    auto frame = std::make_shared<Keyframe>(id, cloud_, GetState());
    frame->SetState(GetState());
    frame->archive_ = archive_;
    frame->parallel_walls_ = parallel_walls_;
    return frame;
}

}  // namespace lightning
