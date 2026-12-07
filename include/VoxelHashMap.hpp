
#pragma once

#include <tsl/robin_map.h>
#include <Eigen/Core>
#include <utils.h>
#include <vector>

struct VoxelHashMap {
    using Voxel = Eigen::Vector3i;

    inline static Voxel PointToVoxel(const PointType &point, const double voxel_size){
        return Voxel(static_cast<int>(std::floor(point.x / voxel_size)),
                    static_cast<int>(std::floor(point.y / voxel_size)),
                    static_cast<int>(std::floor(point.z / voxel_size)));
    }

    inline static Voxel PointToVoxel(const V3D &point, const double voxel_size){
        return Voxel(static_cast<int>(std::floor(point.x() / voxel_size)),
                    static_cast<int>(std::floor(point.y() / voxel_size)),
                    static_cast<int>(std::floor(point.z() / voxel_size)));
    }

    struct VoxelBlock {
        std::vector<PointType> points;
        int num_points_;
        VoxelBlock(const int max_points) : num_points_(max_points) {
            points.reserve(static_cast<size_t>(num_points_));
        }

        inline void AddPoint(const PointType &point) {
            if (points.size() < static_cast<size_t>(num_points_)) points.emplace_back(point);
        }

        // inline void AddPoint(const PointType &point) {
        //     if (points.size() < static_cast<size_t>(num_points_)) {
        //         auto it = std::lower_bound(points.begin(), points.end(), point,
        //             [](const PointType &a, const PointType &b) {
        //                 return a.intensity < b.intensity;
        //             });
        //         points.insert(it, point);
        //     } else if (point.intensity > points.front().intensity) {
        //         // Remove the worst (lowest intensity) point at front
        //         points.erase(points.begin());
        //         // Insert new point in sorted position
        //         auto it = std::lower_bound(points.begin(), points.end(), point,
        //             [](const PointType &a, const PointType &b) {
        //                 return a.intensity < b.intensity;
        //             });
        //         points.insert(it, point);
        //     }
        // }
    };
    struct VoxelHash {
        size_t operator()(const Voxel &voxel) const {
            const uint32_t *vec = reinterpret_cast<const uint32_t *>(voxel.data());
            return ((1 << 20) - 1) & (vec[0] * 73856093 ^ vec[1] * 19349669 ^ vec[2] * 83492791);
        }
    };

    VoxelHashMap() = default;

    explicit VoxelHashMap(double voxel_size, double max_distance, int max_points_per_voxel)
        : voxel_size_(voxel_size),
          max_distance_(max_distance),
          max_points_per_voxel_(max_points_per_voxel) {}
    
    VoxelHashMap(const VoxelHashMap&) = delete;
    VoxelHashMap& operator=(const VoxelHashMap&) = delete;

    VoxelHashMap(VoxelHashMap&&) noexcept = default;
    VoxelHashMap& operator=(VoxelHashMap&&) noexcept = default;
    
    std::tuple<PointType, double> GetClosestNeighbor(const PointType &query) const;

    void GetClosestNeighbors_optimized(const PointType &query, const int k_nn, PointVector &neighbors, const double max_radius_sq) const;
    void GetClosestNeighbors_parallel(const PointType &query, const int k_nn, PointVector &neighbors, const double max_radius_sq) const;
    void GetCLosestVoxel(const PointType &query, PointVector &neighbors, const int k_nn, const double max_radius_sq) const;
    void GetDualClosestNeighbors_(const PointType &query, const int k_nn,PointVector &neighbors, const double max_radius_sq, const double voxel_size) const;

    inline void Clear() { map_.clear(); }
    inline bool Empty() const { return map_.empty(); }
    void Update(const PointCloudXYZI::Ptr &points, const Eigen::Vector3d &origin);
    void Update(const PointCloudXYZI::Ptr &points, const Sophus::SE3 &pose);
    void AddPoints(const PointCloudXYZI::Ptr &points);
    void RemovePointsFarFromLocation(const Eigen::Vector3d &origin);

    void grid_to_pc(PointCloudXYZI &pc) const;

    static void VoxelDownsample(const PointCloudXYZI::Ptr &frame_in, PointCloudXYZI::Ptr &frame_out, const double &voxel_size);
    
    static void VoxelDownsample_kN(const PointCloudXYZI::Ptr &frame, PointCloudXYZI::Ptr &frame_out, const double &voxel_size, const int &k);

    void populateSrcGrid(const PointCloudXYZI::Ptr& frame,const double voxel_size);

    template <typename PointT>
    void VoxelDownsample_template(const typename pcl::PointCloud<PointT>::Ptr &frame,
        typename pcl::PointCloud<PointT>::Ptr &frame_out,
        const double &voxel_size)
    {
        tsl::robin_map<Voxel, PointT, VoxelHash> grid;
        grid.reserve(frame->size());

        frame_out->clear();

        for (const auto &point : frame->points)
        {
            const auto voxel = Voxel(static_cast<int>(std::floor(point.x / voxel_size)),
                                     static_cast<int>(std::floor(point.y / voxel_size)),
                                     static_cast<int>(std::floor(point.z / voxel_size)));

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

    void ComputeCovariancesVoxelHash(const PointCloudXYZI::Ptr &source, const PointCloudXYZI::Ptr &queries,
    std::vector<M3D> &covs, const double voxel_size = 0.5,const int min_pts = 5) const;

    // static void VoxelDownsample_test(const PointCloudXYZI::Ptr &frame_in, PointCloudXYZI::Ptr &frame_out, const double &voxel_size);

    double voxel_size_ ;//= 0.5;
    double max_distance_;// = 100.;
    int max_points_per_voxel_;// = 5;
    tsl::robin_map<Voxel, VoxelBlock, VoxelHash> map_;

    tsl::robin_map<Voxel, PointType, VoxelHash> src_grid;
};

