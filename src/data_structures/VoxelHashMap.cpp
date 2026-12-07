
#include "VoxelHashMap.hpp"
#include <Eigen/Core>
#include <algorithm>
#include <limits>
#include <tuple>
#include <utility>
#include <vector>
#include <array>

#include <tsl/robin_set.h>

namespace
{
    using Voxel = Eigen::Vector3i;
    static const std::array<Voxel, 27> voxel_shifts{
        {Voxel{0, 0, 0}, Voxel{1, 0, 0}, Voxel{-1, 0, 0}, Voxel{0, 1, 0}, Voxel{0, -1, 0},
         Voxel{0, 0, 1}, Voxel{0, 0, -1}, Voxel{1, 1, 0}, Voxel{1, -1, 0}, Voxel{-1, 1, 0},
         Voxel{-1, -1, 0}, Voxel{1, 0, 1}, Voxel{1, 0, -1}, Voxel{-1, 0, 1}, Voxel{-1, 0, -1},
         Voxel{0, 1, 1}, Voxel{0, 1, -1}, Voxel{0, -1, 1}, Voxel{0, -1, -1}, Voxel{1, 1, 1},
         Voxel{1, 1, -1}, Voxel{1, -1, 1}, Voxel{1, -1, -1}, Voxel{-1, 1, 1}, Voxel{-1, 1, -1},
         Voxel{-1, -1, 1}, Voxel{-1, -1, -1}}};
} // namespace

// void VoxelHashMap::ComputeCovariancesVoxelHash(const PointCloudXYZI::Ptr &source, const PointCloudXYZI::Ptr &queries,
//     std::vector<Eigen::Matrix3d> &covs, const double voxel_size, const int min_pts) const
// {
//     tsl::robin_map<Voxel, std::vector<int>, VoxelHash> vmap;
//     vmap.reserve(source->size());
//     for (int idx = 0; idx < static_cast<int>(source->size()); ++idx)
//     {
//         vmap[PointToVoxel(source->points[idx], voxel_size)].push_back(idx);
//     }

//     const int N = static_cast<int>(queries->size());
//     // covs.assign(N, Eigen::Matrix3d::Zero());

// #ifdef MP_EN
// #pragma omp parallel for schedule(dynamic, 32) num_threads(NUM_THREADS)
// #endif
//     for (int i = 0; i < N; ++i)
//     {
//         const auto &q = queries->points[i];
//         const Voxel base_voxel = PointToVoxel(q, voxel_size);

//         const auto it = vmap.find(base_voxel);
//         if (it == vmap.end() || static_cast<int>(it->second.size()) < min_pts)
//         {
//             covs[i] = M3D::Identity();
//             continue;
//         }

//         const std::vector<int> &indices = it->second;
//         const int count = static_cast<int>(indices.size());

//         V3D mean = V3D::Zero();
//         for (const int idx : indices)
//         {
//             const auto &p = source->points[idx];
//             mean += V3D(p.x, p.y, p.z);
//         }
//         mean /= static_cast<double>(count);

//         M3D cov = M3D::Zero();
//         for (const int idx : indices)
//         {
//             const auto &p = source->points[idx];
//             const V3D d = V3D(p.x, p.y, p.z) - mean;
//             cov.noalias() += d * d.transpose();
//         }
//         cov /= static_cast<double>(count);
//         cov += 1e-6 * Eigen::Matrix3d::Identity();

//         //to be tested
//         // Eigen::SelfAdjointEigenSolver<M3D> es(cov);
//         // M3D U = es.eigenvectors();
//         // const auto &eigenvalues = es.eigenvalues();
//         // double lambda0 = eigenvalues(0); // smallest
//         // double lambda1 = eigenvalues(1);
//         // double lambda2 = eigenvalues(2);
//         // M3D D = M3D::Identity();
//         // D(0,0)=lambda0;//1.0;
//         // D(1,1)=1.0;
//         // D(2,2)=lambda2;//0.001;
//         // cov = U * D * U.transpose();

//         covs[i] = cov;
//     }
// }

void VoxelHashMap::VoxelDownsample(const PointCloudXYZI::Ptr &frame, PointCloudXYZI::Ptr &frame_out,
                                   const double &voxel_size)
{
    tsl::robin_map<Voxel, PointType, VoxelHash> grid;
    grid.reserve(frame->size());
    frame_out->clear();
    for (const auto &point : frame->points)
    {
        const auto &voxel = PointToVoxel(point, voxel_size);
        if (grid.contains(voxel))
            continue;
        grid.insert({voxel, point});
    }
    frame_out->reserve(grid.size());
    for (const auto &[voxel, point] : grid)
    {
        (void)voxel;
        frame_out->push_back(point);
    }
}

void VoxelHashMap::populateSrcGrid(const PointCloudXYZI::Ptr &frame, const double voxel_size)
{
    src_grid.clear();
    src_grid.reserve(frame->size());

    for (const auto &point : frame->points)
    {
        const Voxel &voxel = PointToVoxel(point, voxel_size);

        src_grid.try_emplace(voxel, point); // Only inserts if key doesn t exist

        // if (src_grid.contains(voxel))
        //     continue;
        // src_grid.insert({voxel, point});
    }
}

void VoxelHashMap::VoxelDownsample_kN(const PointCloudXYZI::Ptr &frame, PointCloudXYZI::Ptr &frame_out, const double &voxel_size, const int &k)
{
    tsl::robin_map<Voxel, std::vector<PointType>, VoxelHash> grid;
    grid.reserve(frame->size());
    frame_out->clear();

    for (const auto &point : frame->points)
    {
        const auto voxel = PointToVoxel(point, voxel_size);

        auto &voxel_points = grid[voxel];
        if (voxel_points.size() < k)
        {
            voxel_points.push_back(point);
        }
    }

    frame_out->reserve(grid.size() * k);
    for (const auto &[voxel, points] : grid)
    {
        (void)voxel;
        for (const auto &point : points)
        {
            frame_out->push_back(point);
        }
    }
}

// void VoxelHashMap::VoxelDownsample_test(const PointCloudXYZI::Ptr &frame, PointCloudXYZI::Ptr &frame_out, const double &voxel_size)
// {
//     tsl::robin_map<Voxel, PointType, VoxelHash> grid;
//     grid.reserve(frame->size());
//     frame_out->clear();
//     for (const auto &point : frame->points)
//     {
//         const auto &voxel = PointToVoxel(point, voxel_size);
//         auto it = grid.find(voxel);
//         if (it == grid.end())
//             grid.insert({voxel, point});
//         else if (point.intensity > it->second.intensity) //high intensity = the point sits on a smooth, locally planar surface
//             it.value() = point;
//     }
//     frame_out->reserve(grid.size());
//     for (const auto &[voxel, point] : grid)
//     {
//         (void)voxel;
//         frame_out->push_back(point);
//     }
// }

// this is used to get the neighbours from map to curr src scan
void VoxelHashMap::GetDualClosestNeighbors_(const PointType &query, const int k_nn, PointVector &neighbors,
                                            const double max_radius_sq, const double voxel_size) const
{
    neighbors.clear();

    if (src_grid.empty())
        return;

    const size_t k = static_cast<size_t>(k_nn);
    const Voxel query_voxel = PointToVoxel(query, voxel_size);

    using Candidate =
        std::pair<double, const PointType *>;

    auto cmp = [](const Candidate &a, const Candidate &b)
    {
        return a.first < b.first;
    };

    using Heap = std::priority_queue<
        Candidate,
        std::vector<Candidate>,
        decltype(cmp)>;

    std::vector<Candidate> storage;
    storage.reserve(k + 1);

    Heap heap(cmp, std::move(storage));

    const auto checkVoxel = [&](const Voxel &voxel)
    {
        const auto it = src_grid.find(voxel);

        if (it == src_grid.end())
            return;

        const PointType &point = it.value();

        const double dx =
            static_cast<double>(point.x) -
            static_cast<double>(query.x);

        const double dy =
            static_cast<double>(point.y) -
            static_cast<double>(query.y);

        const double dz =
            static_cast<double>(point.z) -
            static_cast<double>(query.z);

        const double dist_sq =
            dx * dx + dy * dy + dz * dz;

        if (dist_sq > max_radius_sq)
            return;

        if (heap.size() == k &&
            dist_sq >= heap.top().first)
        {
            return;
        }

        heap.emplace(dist_sq, &point);

        if (heap.size() > k)
            heap.pop();
    };

    // Original 3x3x3 search: 27 voxel lookups.
    for (const Voxel &shift : voxel_shifts)
        checkVoxel(query_voxel + shift);

    // initial 27 voxels did not contain enough points,
    if (heap.size() < k)
    {
        constexpr int layer = 2;

        for (int dx = -layer; dx <= layer; ++dx)
        {
            for (int dy = -layer; dy <= layer; ++dy)
            {
                for (int dz = -layer; dz <= layer; ++dz)
                {
                    // Only the outer layer; skip the original 3x3x3.
                    if (std::abs(dx) != layer &&
                        std::abs(dy) != layer &&
                        std::abs(dz) != layer)
                    {
                        continue;
                    }

                    checkVoxel(query_voxel + Voxel{dx, dy, dz});
                }
            }
        }
    }

    neighbors.resize(heap.size());

    size_t index = heap.size();

    while (!heap.empty())
    {
        neighbors[--index] = *heap.top().second;
        heap.pop();
    }
}

// this one i tried  now
//  void VoxelHashMap::GetClosestNeighbors_optimized(const PointType &query, const int k_nn, PointVector &neighbors, const double max_radius_sq) const
//  {
//      neighbors.clear();

//     const auto query_voxel = PointToVoxel(query, voxel_size_);
//     const size_t k = static_cast<size_t>(k_nn);

//     using Candidate = std::pair<double, const PointType *>;

//     auto cmp = [](const Candidate &a, const Candidate &b)
//     {
//         return a.first < b.first; // max-heap: worst distance on top
//     };

//     std::vector<Candidate> heap_container;
//     heap_container.reserve(k + 1);

//     std::priority_queue<Candidate, std::vector<Candidate>, decltype(cmp)> heap(cmp, std::move(heap_container));

//     for (size_t i = 0; i < voxel_shifts.size(); ++i)
//     {
//         const auto &shift = voxel_shifts[i];
//         const auto it = map_.find(query_voxel + shift);
//         if (it != map_.end())
//         {
//             for (const auto &p : it.value().points)
//             {
//                 const double dx = p.x - query.x;
//                 const double dy = p.y - query.y;
//                 const double dz = p.z - query.z;
//                 const double dist_sq = dx * dx + dy * dy + dz * dz;

//                 if (dist_sq > max_radius_sq)
//                     continue;

//                 if (heap.size() == k && dist_sq >= heap.top().first)
//                     continue;

//                 heap.push({dist_sq, &p});
//                 if (heap.size() > k)
//                     heap.pop();
//             }
//         }

//         // early-exit - if i found enough neighbours in voxel 0 (first one).
//         if (i == 0 && heap.size() >= k)
//             break;
//     }

//     neighbors.resize(heap.size());
//     size_t idx = heap.size();
//     while (!heap.empty())
//     {
//         neighbors[--idx] = *heap.top().second;
//         heap.pop();
//     }
// }

// #the old implementation of the gen neighbours used
void VoxelHashMap::GetClosestNeighbors_optimized(
    const PointType &query, const int k_nn,
    PointVector &neighbors, const double max_radius_sq) const
{
    neighbors.clear();

    const auto voxel = PointToVoxel(query, voxel_size_);
    const size_t k = static_cast<size_t>(k_nn);

    using Candidate = std::pair<double, const PointType *>;

    auto cmp = [](const Candidate &a, const Candidate &b)
    {
        return a.first < b.first; // max-heap: worst distance on top
    };

    std::vector<Candidate> heap_container;
    heap_container.reserve(k + 1);

    std::priority_queue<Candidate, std::vector<Candidate>, decltype(cmp)> heap(cmp, std::move(heap_container));

    for (const auto &shift : voxel_shifts)
    {
        const auto it = map_.find(voxel + shift);
        if (it == map_.end())
            continue;

        for (const auto &p : it.value().points)
        {
            const double dx = p.x - query.x;
            const double dy = p.y - query.y;
            const double dz = p.z - query.z;
            const double dist_sq = dx * dx + dy * dy + dz * dz;

            if (dist_sq > max_radius_sq)
                continue;
            if (heap.size() == k && dist_sq >= heap.top().first)
                continue;

            heap.push({dist_sq, &p});
            if (heap.size() > k)
                heap.pop();
        }
    }

    neighbors.resize(heap.size());
    size_t idx = heap.size();
    while (!heap.empty())
    {
        neighbors[--idx] = *heap.top().second;
        heap.pop();
    }
}

void VoxelHashMap::GetClosestNeighbors_parallel(
    const PointType &query, const int k_nn,
    PointVector &neighbors, const double max_radius_sq) const
{
    neighbors.clear();

    const auto voxel = PointToVoxel(query, voxel_size_);
    const size_t k = static_cast<size_t>(k_nn);

    using Candidate = std::pair<double, const PointType *>;

    auto cmp = [](const Candidate &a, const Candidate &b)
    {
        return a.first < b.first; // max-heap: worst on top
    };

    using Heap = std::priority_queue<Candidate, std::vector<Candidate>, decltype(cmp)>;

    const int n_shifts = static_cast<int>(voxel_shifts.size());

    // one heap per thread, allocated once outside the loop
    int n_threads = 0;
#pragma omp parallel
    {
#pragma omp single
        n_threads = omp_get_num_threads();
    }

    std::vector<Heap> local_heaps;
    local_heaps.reserve(n_threads);
    for (int i = 0; i < n_threads; ++i)
    {
        std::vector<Candidate> c;
        c.reserve(k + 1);
        local_heaps.emplace_back(cmp, std::move(c));
    }

#pragma omp parallel for schedule(dynamic, 4)
    for (int s = 0; s < n_shifts; ++s)
    {
        const auto it = map_.find(voxel + voxel_shifts[s]);
        if (it == map_.end())
            continue;

        Heap &heap = local_heaps[omp_get_thread_num()];

        for (const auto &p : it.value().points)
        {
            const double dx = p.x - query.x;
            const double dy = p.y - query.y;
            const double dz = p.z - query.z;
            const double dist_sq = dx * dx + dy * dy + dz * dz;

            if (dist_sq > max_radius_sq)
                continue;
            if (heap.size() == k && dist_sq >= heap.top().first)
                continue;

            heap.push({dist_sq, &p});
            if (heap.size() > k)
                heap.pop();
        }
    }

    // merge all local heaps into one
    Heap merged(cmp);
    for (auto &heap : local_heaps)
    {
        while (!heap.empty())
        {
            const auto &c = heap.top();
            if (merged.size() < k || c.first < merged.top().first)
            {
                if (merged.size() == k)
                    merged.pop();
                merged.push(c);
            }
            heap.pop();
        }
    }

    neighbors.resize(merged.size());
    size_t idx = merged.size();
    while (!merged.empty())
    {
        neighbors[--idx] = *merged.top().second;
        merged.pop();
    }
}

void VoxelHashMap::GetCLosestVoxel(const PointType &query, PointVector &neighbors, const int k_nn, const double max_radius_sq) const
{
    neighbors.clear();

    const auto query_voxel = PointToVoxel(query, voxel_size_);

    auto search = map_.find(query_voxel);
    if (search == map_.end())
        return;

    const auto &points = search.value().points;
    int n = points.size();
    if (n < k_nn)
    {
        return;
    }
    neighbors.resize(points.size());
    int i = 0;
    for (const auto &p : points)
    {
        const double dx = p.x - query.x;
        const double dy = p.y - query.y;
        const double dz = p.z - query.z;

        const double dist2 = dx * dx + dy * dy + dz * dz;

        if (dist2 < max_radius_sq)
        {
            neighbors[i] = p;
            i++;
        }
    }
}

std::tuple<PointType, double> VoxelHashMap::GetClosestNeighbor(const PointType &query) const
{
    const auto voxel = PointToVoxel(query, voxel_size_);
    PointType closest_neighbor;
    double closest_distance = std::numeric_limits<double>::max();

    for (const auto &voxel_shift : voxel_shifts)
    {
        const auto query_voxel = voxel + voxel_shift;
        auto search = map_.find(query_voxel);
        if (search == map_.end())
            continue;

        const auto &points = search.value().points;

        for (const auto &p : points)
        {
            const double dx = p.x - query.x;
            const double dy = p.y - query.y;
            const double dz = p.z - query.z;

            const double dist2 = dx * dx + dy * dy + dz * dz;

            if (dist2 < closest_distance)
            {
                closest_distance = dist2;
                closest_neighbor = p;
            }
        }
    }

    return {closest_neighbor, std::sqrt(closest_distance)};
}

void VoxelHashMap::grid_to_pc(PointCloudXYZI &pc) const
{
    pc.clear();
    pc.reserve(max_points_per_voxel_ * map_.size()); /* Heuristic estimate */
    float intensity = 0;
    for (const auto &[voxel, voxel_block] : map_)
    {
        (void)voxel;
        intensity++;
        for (const auto &point : voxel_block.points)
        {
            PointType p = point;
            p.intensity = intensity;
            pc.push_back(p);
        }
    }
}

int update_count_ = 0;

void VoxelHashMap::Update(const PointCloudXYZI::Ptr &points, const V3D &origin)
{
    // update_count_++;
    std::cout << "Update map with " << points->size() << " points" << std::endl;

    // const auto start = std::chrono::steady_clock::now();

    AddPoints(points);

    // const auto end = std::chrono::steady_clock::now();

    // if (++update_count_ % 50 == 0)
    // {
        RemovePointsFarFromLocation(origin);
    // }

    // const auto end2 = std::chrono::steady_clock::now();

    // const double duration_ms1 = std::chrono::duration<double, std::milli>(end - start).count();
    // const double duration_ms2 = std::chrono::duration<double, std::milli>(end2 - end).count();

    // std::cout << "AddPoints duration_ms1:" << duration_ms1 << ", RemovePointsFarFromLocation:" << duration_ms2 << std::endl;
}

void VoxelHashMap::Update(const PointCloudXYZI::Ptr &points, const Sophus::SE3 &pose)
{
    PointCloudXYZI::Ptr points_transformed(new PointCloudXYZI);
    *points_transformed = *points;
    TransformPoints<PointType>(pose, points_transformed);
    const V3D &origin = pose.translation();
    Update(points_transformed, origin);
}

void VoxelHashMap::AddPoints(const PointCloudXYZI::Ptr &points)
{

    // new approach-----------------------
    std::for_each(points->points.cbegin(), points->points.cend(), [&](const auto &point)
                  {
        const auto voxel = PointToVoxel(point, voxel_size_);
        auto [it, inserted] = map_.try_emplace(voxel, max_points_per_voxel_);
        it.value().AddPoint(point); });

    // prev approach-----------------------------
    //  std::for_each(points->points.cbegin(), points->points.cend(), [&](const auto &point)
    //                {
    //      const auto &voxel = PointToVoxel(point, voxel_size_);
    //      auto search = map_.find(voxel);
    //      if (search != map_.end()){
    //          auto &voxel_block = search.value();
    //          voxel_block.AddPoint(point);
    //      }else{
    //          VoxelBlock block(max_points_per_voxel_);
    //          block.AddPoint(point);
    //          map_.insert({voxel, block});
    //      } });
}

void VoxelHashMap::RemovePointsFarFromLocation(const V3D &origin)
{
    // std::cout << "max_points_per_voxel_:" << max_points_per_voxel_ << std::endl;
    const double max_distance2 = max_distance_ * max_distance_;
    for (auto it = map_.begin(); it != map_.end();)
    {
        const auto &pt = it->second.points.front();
        const double dx = pt.x - origin.x();
        const double dy = pt.y - origin.y();
        const double dz = pt.z - origin.z();

        const double dist2 = dx * dx + dy * dy + dz * dz;
        if (dist2 > max_distance2)
        {
            it = map_.erase(it);
        }
        else
        {
            ++it;
        }
    }

    // A different approach ---------------------------------------------------------
    // const auto origin_voxel = PointToVoxel(origin, voxel_size_);
    // const int max_dist = static_cast<int>(max_distance_ / voxel_size_) + 1;
    // const int threshold = max_dist * max_dist;

    // for (auto it = map_.begin(); it != map_.end();)
    // {
    //     if ((it->first - origin_voxel).squaredNorm() > threshold)
    //         it = map_.erase(it);
    //     else
    //         ++it;
    // }


    // shrink back down
    if (map_.load_factor() < map_.max_load_factor() * 0.25f) {  // heuristic
        map_.rehash(static_cast<size_t>(std::ceil(map_.size() / map_.max_load_factor())));
    }

}
