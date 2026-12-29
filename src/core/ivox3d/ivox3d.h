//
// Created by xiang on 2021/9/16.
//
#pragma once

#include <glog/logging.h>
#include <algorithm>
#include <execution>
#include <array>
#include <list>
#include <thread>
#include <cstdint>
#include <vector>

#include "common/eigen_types.h"
#include "core/ivox3d/ivox3d_node.hpp"
#include "core/lightning_math.hpp"

namespace lightning {

enum class IVoxNodeType {
    DEFAULT,  // linear ivox
    XYZ,      // geometry-only cell for the LIO matching cache
    PHC,      // phc ivox
};

/// traits for NodeType
template <IVoxNodeType node_type, typename PointT, int dim>
struct IVoxNodeTypeTraits {};

template <typename PointT, int dim>
struct IVoxNodeTypeTraits<IVoxNodeType::DEFAULT, PointT, dim> {
    using NodeType = IVoxNode<PointT, dim>;
};

template <typename PointT, int dim>
struct IVoxNodeTypeTraits<IVoxNodeType::XYZ, PointT, dim> {
    using NodeType = IVoxNode<PointT, dim, true>;
};

template <typename PointT, int dim>
struct IVoxNodeTypeTraits<IVoxNodeType::PHC, PointT, dim> {
    using NodeType = IVoxNodePhc<PointT, dim>;
};

template <int dim = 3, IVoxNodeType node_type = IVoxNodeType::DEFAULT, typename PointType = pcl::PointXYZ>
class IVox {
   public:
    using KeyType = Eigen::Matrix<int, dim, 1>;
    using PtType = Eigen::Matrix<float, dim, 1>;
    using NodeType = typename IVoxNodeTypeTraits<node_type, PointType, dim>::NodeType;
    using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;
    using DistPoint = typename NodeType::DistPoint;

    enum class NearbyType {
        CENTER,  // center only
        NEARBY6,
        NEARBY18,
        NEARBY26,
    };

    struct Options {
        float resolution_ = 0.2;                        // ivox resolution
        float inv_resolution_ = 10.0;                   // inverse resolution
        NearbyType nearby_type_ = NearbyType::NEARBY6;  // nearby range
        std::size_t capacity_ = 1000000;                // capacity
    };

    /**
     * constructor
     * @param options  ivox options
     */
    explicit IVox(Options options) : options_(options) {
        options_.inv_resolution_ = 1.0 / options_.resolution_;
        GenerateNearbyGrids();
    }

    /**
     * add points
     * @param points_to_add
     */
    void AddPoints(const PointVector& points_to_add, IVox* frozen = nullptr);

    // Merge verified observations only into cells already shadowing the
    // parent. All other cells fall through, so normal driving cannot evict
    // provisional geometry simply by allocating duplicates of trusted cells.
    void FollowTrusted(const PointVector& points) {
        ++generation_;
        for (const auto& pt : points) {
            auto it = Find(Pos2Grid(math::ToEigen<float, dim>(pt)));
            if (it != grids_cache_.end()) it->second.InsertPoint(pt);
        }
    }
    IVox(const IVox&) = delete;
    IVox& operator=(const IVox&) = delete;

    /// get nn
    bool GetClosestPoint(const PointType& pt, PointType& closest_pt);

    /// get nn with condition
    bool GetClosestPoint(const PointType& pt, PointVector& closest_pt, int max_num = 5, double max_range = 5.0);

    // Valid only during one immutable scan update. Cache occupied cells in the
    // exact stencil order. Distances and the partial sorts still run on every pose.
    struct Neighborhood {
        KeyType key;
        uint64_t generation = 0;
        int count = -1;
        std::array<NodeType*, 27> nodes;
        Neighborhood() {}  // Only [0,count) is read, and key only after filling.
    };

    // Zero-initialize per serial block. All pointers refer to earlier points
    // in this same block, with a single immutable target and frozen parent.
    using NeighborhoodBatch = std::array<const Neighborhood*, 32>;

    // Index a worker-local buffer. A collision is only a cache miss:
    // GetClosestPoint still compares the full grid key and generation.
    uint64_t NeighborhoodHash(const PointType& pt) const { return Hash(Pos2Grid(math::ToEigen<float, dim>(pt))); }

    // A worker owns this buffer for a short block of independent queries.
    // Reuse only storage, never candidates from an earlier point.
    bool GetClosestPoint(const PointType& pt, PointVector& closest_pt, int max_num, double max_range,
                         std::vector<DistPoint>& candidates, Neighborhood* cells = nullptr, bool* unchanged = nullptr,
                         IVox* frozen = nullptr, NeighborhoodBatch* batch = nullptr);

    // Recovery scoring uses only min(distance^2, cap), never the identity
    // of a nearest point. Visit the same cells without sorting or storing hits.
    // A copied cell already includes the surviving parent returns. Combining
    // distances from both layers would resurrect evicted (stale) returns.
    NodeType* FindCell(const KeyType& key, IVox* parent = nullptr) {
        return FindCellHashed(key, Hash(key), parent);
    }

    float CappedSquaredDistance(const PointType& pt, float cap, IVox* parent = nullptr) {
        static_assert(node_type == IVoxNodeType::XYZ && dim == 3);
        const auto key = Pos2Grid(math::ToEigen<float, dim>(pt));
        const Eigen::Vector3f query = pt.getVector3fMap();
        const auto raw = RawHash(key);
        for (size_t j = 0; j < nearby_grids_.size(); ++j) {
            auto* cell = FindCellHashed(key + nearby_grids_[j], FoldHash(raw + delta_hashes_[j]), parent);
            if (!cell) continue;
            const auto& node = *cell;
            for (size_t i = 0; i < node.Size(); ++i) {
                const Eigen::Vector3f diff = node.GetPoint(i).getVector3fMap() - query;
                cap = std::min(cap, diff.squaredNorm());
            }
        }
        return cap;
    }

    // Scan-local, single-threaded scratch. Pack returns from the exact same
    // stencil in traversal order. Neighbouring trials can then score each
    // ray without chasing up to 27 pointers. Never cache a distance.
    class ScoreCache {
       public:
        explicit ScoreCache(IVox& grid, IVox* parent = nullptr)
            : grid_(grid), parent_(parent), cells_(32768), generation_(grid.generation_),
              parent_generation_(parent ? parent->generation_ : 0) {
            points_.reserve(limit);
        }
        float Distance(const Eigen::Vector3f& query, float cap) {
            static_assert(node_type == IVoxNodeType::XYZ && dim == 3);
            if (grid_.generation_ != generation_ || (parent_ && parent_->generation_ != parent_generation_)) {
                if (parent_) parent_generation_ = parent_->generation_;
                generation_ = grid_.generation_;
                points_.clear();
                ++epoch_;
            }
            const auto key = grid_.Pos2Grid(query);
            const auto raw = RawHash(key);
            auto& e = cells_[FoldHash(raw) & (cells_.size() - 1)];
            if (e.epoch != epoch_ || e.key != key) {
                Neighborhood nb;
                nb.count = 0;
                size_t count = 0;
                for (size_t j = 0; j < grid_.nearby_grids_.size(); ++j) {
                    auto* cell = grid_.FindCellHashed(key + grid_.nearby_grids_[j],
                                                      FoldHash(raw + grid_.delta_hashes_[j]), parent_);
                    if (!cell) continue;
                    nb.nodes[nb.count++] = cell;
                    count += cell->Size();
                }
                if (count > limit) {
                    for (int j = 0; j < nb.count; ++j)
                        for (size_t i = 0; i < nb.nodes[j]->Size(); ++i)
                            cap = std::min(cap,(nb.nodes[j]->GetPoint(i).getVector3fMap()-query).squaredNorm());
                    return cap;
                }
                if (points_.size()+count > limit) {
                    points_.clear();
                    ++epoch_;
                }
                e.key = key;
                e.epoch = epoch_;
                e.first = points_.size();
                for (int j = 0; j < nb.count; ++j) {
                    const auto& node = *nb.nodes[j];
                    for (size_t i = 0; i < node.Size(); ++i)
                        points_.emplace_back(node.GetPoint(i).getVector3fMap());
                }
                e.end = points_.size();
            }
            for (unsigned j = e.first; j < e.end; ++j)
                cap = std::min(cap,(points_[j]-query).squaredNorm());
            return cap;
        }
       private:
        static constexpr size_t limit = 131072;
        struct Entry {
            uint64_t epoch = 0;
            KeyType key;
            unsigned first, end;
        };
        IVox& grid_;
        IVox* parent_;
        std::vector<Entry> cells_;
        std::vector<Eigen::Vector3f> points_;
        uint64_t generation_, parent_generation_, epoch_ = 1;
    };

    void RecentSamples(const Eigen::Vector3f& origin, std::vector<Eigen::Vector3f>& out) const {
        static_assert(node_type == IVoxNodeType::XYZ && dim == 3);
        size_t remaining = 8192;
        out.reserve(2*remaining);
        for (const auto& cell : grids_cache_) {
            const auto& node = cell.second;
            for (size_t j=0; j<node.Size(); j+=(node.Size()+1)/2)
                out.push_back(node.GetPoint(j).getVector3fMap() - origin);
            if (--remaining == 0) break;
        }
    }

    /// get nn in cloud
    bool GetClosestPoint(const PointVector& cloud, PointVector& closest_cloud);

    /// get number of points
    size_t NumPoints() const;

    /// get number of valid grids
    size_t NumValidGrids() const;
    uint64_t Generation() const { return generation_; }

    // Stable iteration order for offline verification, with no mutable iterators.
    template <class Visitor>
    void VisitCells(Visitor visit) const {
        for (const auto& cell : grids_cache_) visit(cell.first, cell.second);
    }

    /// get statistics of the points
    std::vector<float> StatGridPoints() const;

   private:
    /// generate the nearby grids according to the given options
    void GenerateNearbyGrids();

    /// position to grid
    KeyType Pos2Grid(const PtType& pt) const;

    Options options_;
    using Cache = std::list<std::pair<KeyType, NodeType>>;
    using Cell = typename Cache::iterator;
    Cache grids_cache_;  // owns the nodes, stable across splice and index growth

    // Most stencil probes miss. Store the hash next to the list iterator so a
    // miss usually needs no pointer chase. Zero marks an empty bucket. Always
    // compare the full signed key on a hash hit, including after wraparound.
    struct Slot {
        uint64_t hash = 0;
        Cell cell{};
    };
    // A scan must not walk the entire LRU when the index grows. Upper bits
    // select a small table, lower bits probe within it. Only the touched
    // table grows, without invalidating a cached node or changing LRU order.
    struct Shard {
        std::vector<Slot> slots = std::vector<Slot>(4);
        size_t used = 0;
    };
    std::array<Shard, 64> shards_{};
    Shard& Table(uint64_t hash) { return shards_[hash >> 58]; }
    uint64_t generation_ = 0;
    // The linear part is additive modulo 2^64 even for negative grid
    // offsets. Fold and remap zero only after adding the stencil offset.
    static uint64_t RawHash(const KeyType& k) {
        return uint64_t(k[0]) * UINT64_C(0x9e3779b185ebca87) +
               uint64_t(k[1]) * UINT64_C(0xc2b2ae3d27d4eb4f) +
               uint64_t(k[2]) * UINT64_C(0x165667b19e3779f9);
    }
    static uint64_t FoldHash(uint64_t h) {
        h ^= h >> 32;
        return h ? h : 1;
    }
    static uint64_t Hash(const KeyType& k) { return FoldHash(RawHash(k)); }
    static size_t Locate(const std::vector<Slot>& slots, const KeyType& key, uint64_t hash) {
        const size_t mask = slots.size() - 1;
        size_t i = hash & mask;
        while (slots[i].hash && (slots[i].hash != hash || slots[i].cell->first != key))
            i = (i + 1) & mask;
        return i;
    }
    Cell FindHashed(const KeyType& key, uint64_t hash) {
        const auto& slots = Table(hash).slots;
        const auto& slot = slots[Locate(slots, key, hash)];
        return slot.hash ? slot.cell : grids_cache_.end();
    }
    Cell Find(const KeyType& key) { return FindHashed(key, Hash(key)); }
    NodeType* FindCellHashed(const KeyType& key, uint64_t hash, IVox* parent) {
        const auto it = FindHashed(key, hash);
        if (it != grids_cache_.end()) return &it->second;
        if (!parent) return nullptr;
        const auto back = parent->FindHashed(key, hash);
        return back == parent->grids_cache_.end() ? nullptr : &back->second;
    }
    static void InsertSlot(std::vector<Slot>& table, Slot entry) {
        const size_t mask = table.size() - 1;
        size_t pos = entry.hash & mask;
        while (table[pos].hash) pos = (pos + 1) & mask;
        table[pos] = entry;
    }
    void IndexFront() {
        const auto hash = Hash(grids_cache_.front().first);
        auto& shard = Table(hash);
        if ((shard.used + 1) * 5 > shard.slots.size() * 3) {
            std::vector<Slot> larger(shard.slots.size() * 2);
            for (const auto& slot : shard.slots)
                if (slot.hash) InsertSlot(larger, slot);
            shard.slots.swap(larger);
        }
        // AddPoints already established that this exact signed key is absent.
        InsertSlot(shard.slots, {hash, grids_cache_.begin()});
        ++shard.used;
    }
    void EvictBack() {
        const auto& key = grids_cache_.back().first;
        const auto hash = Hash(key);
        auto& shard = Table(hash);
        auto& slots = shard.slots;
        --shard.used;
        size_t hole = Locate(slots, key, hash);
        const size_t mask = slots.size() - 1;
        // Close a gap only if it lies on the next cell's probe path.
        for (size_t j = (hole + 1) & mask; slots[j].hash; j = (j + 1) & mask) {
            const size_t home = slots[j].hash & mask;
            if (((hole - home) & mask) < ((j - home) & mask)) {
                slots[hole] = slots[j];
                hole = j;
            }
        }
        slots[hole] = {};
        grids_cache_.pop_back();
    }
    std::vector<KeyType> nearby_grids_;                    // nearbys
    std::array<uint64_t, 27> delta_hashes_{};  // Same order and length in use as nearby_grids_.
};

template <int dim, IVoxNodeType node_type, typename PointType>
bool IVox<dim, node_type, PointType>::GetClosestPoint(const PointType& pt, PointType& closest_pt) {
    std::vector<DistPoint> candidates;
    auto key = Pos2Grid(math::ToEigen<float, dim>(pt));
    std::for_each(nearby_grids_.begin(), nearby_grids_.end(), [&key, &candidates, &pt, this](const KeyType& delta) {
        auto dkey = key + delta;
        auto iter = Find(dkey);
        if (iter != grids_cache_.end()) {
            DistPoint dist_point;
            bool found = iter->second.NNPoint(pt, dist_point);
            if (found) {
                candidates.emplace_back(dist_point);
            }
        }
    });

    if (candidates.empty()) {
        return false;
    }

    auto iter = std::min_element(candidates.begin(), candidates.end());
    closest_pt = iter->Get();
    return true;
}

template <int dim, IVoxNodeType node_type, typename PointType>
bool IVox<dim, node_type, PointType>::GetClosestPoint(const PointType& pt, PointVector& closest_pt, int max_num,
                                                      double max_range) {
    std::vector<DistPoint> candidates;
    return GetClosestPoint(pt, closest_pt, max_num, max_range, candidates);
}

template <int dim, IVoxNodeType node_type, typename PointType>
bool IVox<dim, node_type, PointType>::GetClosestPoint(const PointType& pt, PointVector& closest_pt, int max_num,
                                                      double max_range, std::vector<DistPoint>& candidates,
                                                      Neighborhood* cells, bool* unchanged, IVox* frozen,
                                                      NeighborhoodBatch* batch) {
    if (unchanged) *unchanged = false;
    candidates.clear();
    candidates.reserve(max_num * nearby_grids_.size());

    auto key = Pos2Grid(math::ToEigen<float, dim>(pt));

// #define INNER_TIMER
#ifdef INNER_TIMER
    static std::unordered_map<std::string, std::vector<int64_t>> stats;
    if (stats.empty()) {
        stats["knn"] = std::vector<int64_t>();
        stats["nth"] = std::vector<int64_t>();
    }
#endif

    bool cached = cells && cells->count >= 0 && cells->generation == generation_ && cells->key == key;
    const Neighborhood** publish = nullptr;
    if (!cached && batch && cells) {
        publish = &(*batch)[Hash(key) % batch->size()];
        const auto* prior = *publish;
        if (prior && prior->count >= 0 && prior->generation == generation_ && prior->key == key) {
            // Only share the ordered stencil, never distances or plane fits.
            // The unused tail of nodes is uninitialized and must not be copied.
            cells->key = key;
            cells->generation = generation_;
            cells->count = prior->count;
            std::copy_n(prior->nodes.begin(), prior->count, cells->nodes.begin());
            cached = true;
        }
    }
    if (cached) {
        for (int i = 0; i < cells->count; ++i)
            cells->nodes[i]->KNNPointByCondition(candidates, pt, max_num, max_range);
    } else {
        if (cells) {
            cells->key = key;
            cells->generation = generation_;
            cells->count = 0;
        }
        // Keep full hashes, not bucket positions. The frozen layer may
        // have a different table size and must run its own collision checks.
        std::array<uint64_t, 27> hashes;
        const auto raw = RawHash(key);
        size_t filled = 0;
#if defined(__GNUC__) || defined(__clang__)
        if (cells && nearby_grids_.size() >= 19 && nearby_grids_.size() <= hashes.size()) {
            while (filled < nearby_grids_.size()) {
                const auto hash = FoldHash(raw + delta_hashes_[filled]);
                hashes[filled++] = hash;
                const auto& slots = Table(hash).slots;
                __builtin_prefetch(&slots[hash & (slots.size() - 1)], 0, 1);
            }
        }
#endif
        for (size_t j = 0; j < nearby_grids_.size(); ++j) {
            const KeyType probe = key + nearby_grids_[j];
            const auto hash = j < filled ? hashes[j] : FoldHash(raw + delta_hashes_[j]);
            auto* node = FindCellHashed(probe, hash, frozen);
            if (!node) continue;
            if (cells) cells->nodes[cells->count++] = node;
            node->KNNPointByCondition(candidates, pt, max_num, max_range);
        }
    }

    if (publish) *publish = cells;  // Empty stencils are also valid.
    if (candidates.empty()) {
        if (unchanged) closest_pt.clear();
        return false;
    }

#ifdef INNER_TIMER
    auto t1 = std::chrono::high_resolution_clock::now();
#endif

    if (candidates.size() <= max_num) {
    } else {
        std::nth_element(candidates.begin(), candidates.begin() + max_num - 1, candidates.end());
        candidates.resize(max_num);
    }
    std::nth_element(candidates.begin(), candidates.begin(), candidates.end());

#ifdef INNER_TIMER
    auto t2 = std::chrono::high_resolution_clock::now();
    auto nth = std::chrono::duration_cast<std::chrono::nanoseconds>(t2 - t1).count();
    stats["nth"].emplace_back(nth);

    constexpr int STAT_PERIOD = 100000;
    if (!stats["nth"].empty() && stats["nth"].size() % STAT_PERIOD == 0) {
        for (auto& it : stats) {
            const std::string& key = it.first;
            std::vector<int64_t>& stat = it.second;
            int64_t sum_ = std::accumulate(stat.begin(), stat.end(), 0);
            int64_t num_ = stat.size();
            stat.clear();
            std::cout << "inner_" << key << "(ns): sum=" << sum_ << " num=" << num_ << " ave=" << 1.0 * sum_ / num_
                      << " ave*n=" << 1.0 * sum_ / STAT_PERIOD << std::endl;
        }
    }
#endif

    // The XYZ cache stores no per-hit attributes. Compare the ordered
    // inputs to the plane fit directly, before expanding to PCL points.
    if constexpr (node_type == IVoxNodeType::XYZ) {
        if (unchanged && closest_pt.size() == candidates.size() &&
            std::equal(candidates.begin(), candidates.end(), closest_pt.begin(),
                       [](const auto& hit, const auto& point) {
                           return hit.point->x() == point.x && hit.point->y() == point.y &&
                                  hit.point->z() == point.z;
                       })) {
            *unchanged = true;
            return true;
        }
    }
    closest_pt.clear();
    closest_pt.reserve(candidates.size());
    for (auto& it : candidates) {
        closest_pt.emplace_back(it.Get());
    }
    return closest_pt.empty() == false;
}

template <int dim, IVoxNodeType node_type, typename PointType>
size_t IVox<dim, node_type, PointType>::NumValidGrids() const {
    return grids_cache_.size();
}

template <int dim, IVoxNodeType node_type, typename PointType>
size_t IVox<dim, node_type, PointType>::NumPoints() const {
    int ret = 0;
    for (const auto& g : grids_cache_) {
        ret += g.second.Size();
    }
    return ret;
}

template <int dim, IVoxNodeType node_type, typename PointType>
void IVox<dim, node_type, PointType>::GenerateNearbyGrids() {
    if (options_.nearby_type_ == NearbyType::CENTER) {
        nearby_grids_.emplace_back(KeyType::Zero());
    } else if (options_.nearby_type_ == NearbyType::NEARBY6) {
        nearby_grids_ = {KeyType(0, 0, 0),  KeyType(-1, 0, 0), KeyType(1, 0, 0), KeyType(0, 1, 0),
                         KeyType(0, -1, 0), KeyType(0, 0, -1), KeyType(0, 0, 1)};
    } else if (options_.nearby_type_ == NearbyType::NEARBY18) {
        nearby_grids_ = {KeyType(0, 0, 0),  KeyType(-1, 0, 0), KeyType(1, 0, 0),   KeyType(0, 1, 0),
                         KeyType(0, -1, 0), KeyType(0, 0, -1), KeyType(0, 0, 1),   KeyType(1, 1, 0),
                         KeyType(-1, 1, 0), KeyType(1, -1, 0), KeyType(-1, -1, 0), KeyType(1, 0, 1),
                         KeyType(-1, 0, 1), KeyType(1, 0, -1), KeyType(-1, 0, -1), KeyType(0, 1, 1),
                         KeyType(0, -1, 1), KeyType(0, 1, -1), KeyType(0, -1, -1)};
    } else if (options_.nearby_type_ == NearbyType::NEARBY26) {
        nearby_grids_ = {KeyType(0, 0, 0),   KeyType(-1, 0, 0),  KeyType(1, 0, 0),   KeyType(0, 1, 0),
                         KeyType(0, -1, 0),  KeyType(0, 0, -1),  KeyType(0, 0, 1),   KeyType(1, 1, 0),
                         KeyType(-1, 1, 0),  KeyType(1, -1, 0),  KeyType(-1, -1, 0), KeyType(1, 0, 1),
                         KeyType(-1, 0, 1),  KeyType(1, 0, -1),  KeyType(-1, 0, -1), KeyType(0, 1, 1),
                         KeyType(0, -1, 1),  KeyType(0, 1, -1),  KeyType(0, -1, -1), KeyType(1, 1, 1),
                         KeyType(-1, 1, 1),  KeyType(1, -1, 1),  KeyType(1, 1, -1),  KeyType(-1, -1, 1),
                         KeyType(-1, 1, -1), KeyType(1, -1, -1), KeyType(-1, -1, -1)};
    } else {
        LOG(ERROR) << "Unknown nearby_type!";
    }
    for (size_t j = 0; j < nearby_grids_.size(); ++j)
        delta_hashes_[j] = RawHash(nearby_grids_[j]);
}

template <int dim, IVoxNodeType node_type, typename PointType>
bool IVox<dim, node_type, PointType>::GetClosestPoint(const PointVector& cloud, PointVector& closest_cloud) {
    std::vector<size_t> index(cloud.size());
    for (int i = 0; i < cloud.size(); ++i) {
        index[i] = i;
    }
    closest_cloud.resize(cloud.size());

    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&cloud, &closest_cloud, this](size_t idx) {
        PointType pt;
        if (GetClosestPoint(cloud[idx], pt)) {
            closest_cloud[idx] = pt;
        } else {
            closest_cloud[idx] = PointType();
        }
    });
    return true;
}

template <int dim, IVoxNodeType node_type, typename PointType>
void IVox<dim, node_type, PointType>::AddPoints(const PointVector& points_to_add, IVox* frozen) {
    ++generation_;
    std::for_each(points_to_add.begin(), points_to_add.end(), [this, frozen](const auto& pt) {
        auto key = Pos2Grid(math::ToEigen<float, dim>(pt));

        auto iter = Find(key);
        if (iter == grids_cache_.end()) {
            PointType center;
            center.getVector3fMap() = key.template cast<float>() * options_.resolution_;

            grids_cache_.push_front({key, NodeType(center, options_.resolution_)});
            // The disposable tracking layer copies a touched cell once.
            // Both neighbour order and per-cell pruning stay unchanged.
            if (frozen) {
                auto it = frozen->Find(key);
                if (it != frozen->grids_cache_.end()) {
                    const auto& src = it->second;
                    for (size_t i = 0; i < src.Size(); ++i) grids_cache_.front().second.InsertPoint(src.GetPoint(i));
                }
            }
            IndexFront();

            grids_cache_.front().second.InsertPoint(pt);

            if (grids_cache_.size() >= options_.capacity_) {
                EvictBack();
            }
        } else {
            iter->second.InsertPoint(pt);
            grids_cache_.splice(grids_cache_.begin(), grids_cache_, iter);
            // list::splice keeps the iterator in the index valid.
        }
    });
}

template <int dim, IVoxNodeType node_type, typename PointType>
Eigen::Matrix<int, dim, 1> IVox<dim, node_type, PointType>::Pos2Grid(const IVox::PtType& pt) const {
    return (pt * options_.inv_resolution_).array().round().template cast<int>();
}

template <int dim, IVoxNodeType node_type, typename PointType>
std::vector<float> IVox<dim, node_type, PointType>::StatGridPoints() const {
    int num = grids_cache_.size(), valid_num = 0, max = 0, min = 100000000;
    int sum = 0, sum_square = 0;
    for (auto& it : grids_cache_) {
        int s = it.second.Size();
        valid_num += s > 0;
        max = s > max ? s : max;
        min = s < min ? s : min;
        sum += s;
        sum_square += s * s;
    }
    float ave = float(sum) / num;
    float stddev = num > 1 ? sqrt((float(sum_square) - num * ave * ave) / (num - 1)) : 0;
    return std::vector<float>{float(valid_num), ave, float(max), float(min), stddev};
}

}  // namespace lightning
