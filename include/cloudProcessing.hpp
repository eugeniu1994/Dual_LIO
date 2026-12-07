#pragma once

#include <unordered_map>
#include <limits>
#include <cmath>
#include <memory>
#include <vector>
#include <algorithm>
#include <unordered_set>

#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>

#include <tsl/robin_map.h>

#include "utils.h"

//these are default, the actual params are taken from the yaml file
struct TreeDetectionParameters
{
    // ground segmentation parameters---------------------------------------------------
    double resolution = 0.3; // Grid resolution 
    double range = 50.0; // max_dist / 2.;
    double ground_low_thr = -0.10; // allow a little below min (noise)
    double ground_high_thr = 0.20; // max height above local min -> ground
    int min_points_in_cell = 2;
    double max_ground_height = -.5; // m in sensor (gravity-aligned) frame.
    bool use_median_filter = false;

    //CLustering parameters--------------------------------------------------------------------------------
    float deltaA_ = 2.5; // the actual elevation
    float deltaR_ = 0.1; // range
    float deltaP_ = 1.5; // the actual azimuth
    double z_slice_clustering = 1.0; // m
    double max_height_above_sensor = 8.; //in clustering discard points above this threshold

    //Cylinder detection parameters---------------------------------------------------------
    double maxRadiusTree_ = .5;   // m
    double minRadiusTree_ = 0.05; // m
    double RANSAC_DistanceThreshold = 0.05; //m
    double minHeightTree_ = 0.3;
    double min_z_tree = -1.0; // 0 is sensor heigh from the car, do not allow trees below this
    
    int minNumPointsTree_ = 20;
    double minEigenVectorAlignment_ = 0.8; // vertical enough

    double voxel_size_tree_map = 0.5; //1 tree per 0.5 m
    double TreeBucketCapacity = 5; // max cylinders in a tree bucket
    double r_gate = 0.05;               //5 cm max diff between the radiuses to be considered same cylinder
    double z_overlap_gate = .4;         //if abs z differences less thatn this-> considered overlap
    double max_range = 100; // max range of the tree map 

    // double max_circle_rmse = 9999999.;
    double max_circle_rmse = 0.025;// 0.03; // based on the data fit
};

struct ElevationCell
{
    double z_min = std::numeric_limits<double>::max();
    double z_max = -std::numeric_limits<double>::max();
    double z_sum = 0.f;
    int count = 0;

    // Populated only when use_median_filter == true
    std::vector<double> z_values;

    void update(double z, bool store_values = false)
    {
        if (z < z_min)
            z_min = z;
        if (z > z_max)
            z_max = z;
        z_sum += z;
        ++count;
        if (store_values)
            z_values.push_back(z);
    }

    double mean() const
    {
        return count > 0 ? z_sum / count : 0.f;
    }

    double median()
    {
        if (z_values.empty())
            return z_min;
        const std::size_t n = z_values.size();
        const std::size_t mid = n / 2;
        std::nth_element(z_values.begin(), z_values.begin() + mid, z_values.end());
        if (n % 2 == 1)
        {
            return z_values[mid];
        }
        const double upper = z_values[mid];
        const double lower = *std::max_element(z_values.begin(),
                                               z_values.begin() + mid);
        return (lower + upper) * 0.5f;
    }
};

struct CellHash
{
    std::size_t operator()(const std::pair<int, int> &p) const noexcept
    {
        std::size_t h1 = std::hash<int>{}(p.first);
        std::size_t h2 = std::hash<int>{}(p.second);
        return h1 ^ (h2 * 2654435761ULL + 0x9e3779b9ULL + (h1 << 6) + (h1 >> 2));
    }
};

// using ElevationMap = std::unordered_map<std::pair<int, int>, ElevationCell, CellHash>;
using ElevationMap = tsl::robin_map<std::pair<int,int>, ElevationCell, CellHash>;

using PointCloud = pcl::PointCloud<PointType>;

class GridMapGroundRemoval
{
public:
    explicit GridMapGroundRemoval(const TreeDetectionParameters &cfg = TreeDetectionParameters{}) : cfg_(cfg) {}

    void detectGround(PointCloudXYZI::Ptr &src_frame) const;

    const TreeDetectionParameters &config() const { return cfg_; }
    void setConfig(const TreeDetectionParameters &cfg) { cfg_ = cfg; }

private:
    TreeDetectionParameters cfg_;

    std::pair<int, int> worldToCell(double x, double y) const
    {
        return {
            static_cast<int>(std::floor(x / static_cast<double>(cfg_.resolution))),
            static_cast<int>(std::floor(y / static_cast<double>(cfg_.resolution)))};
    }
};

//-----------------------------------------------------------------
struct PointAPR
{
    float azimuth;
    float polar_angle;
    float range;
};

struct Voxel
{
    bool haspoint = false;
    int cluster = -1;
    std::vector<int> index;
};

// Curved-Voxel Clustering
class CVC
{
public:
    ~CVC() {};
    
    explicit CVC(const TreeDetectionParameters &cfg = TreeDetectionParameters{}) : cfg_(cfg) {

        max_height_above_sensor = cfg.max_height_above_sensor;
        deltaA_ = cfg.deltaA_;
        deltaR_ = cfg.deltaR_;
        deltaP_ = cfg.deltaP_;
    }

    void calculateAPR(pcl::PointCloud<PointType> &cloud_IN, std::vector<PointAPR> &vapr);
    void calculateAPR_with_indices(pcl::PointCloud<PointType> &cloud_IN, const std::vector<int> &indices, std::vector<PointAPR> &vapr);
    void build_hash_table(const std::vector<PointAPR> &vapr, std::unordered_map<int, Voxel> &map_out);
    void find_neighbors(int polar, int range, int azimuth, std::vector<int> &neighborindex);
    bool most_frequent_value(std::vector<int> &values, std::vector<int> &cluster_index);
    void mergeClusters(std::vector<int> &cluster_indices, int idx1, int idx2);
    std::vector<int> cluster_old(std::unordered_map<int, Voxel> &map_in, const std::vector<PointAPR> &vapr);
    std::vector<int> cluster(std::unordered_map<int, Voxel> &map_in, const std::vector<PointAPR> &vapr);

    void process(pcl::PointCloud<PointType> &cloud_IN_gravity_aligned, bool debug = false);
    void process_with_slices(pcl::PointCloud<PointType> &cloud_IN_gravity_aligned, bool debug = false, float z_slice_size = 0);

    std::unordered_map<int, std::vector<int>> cluster_to_indices;
    std::vector<int> original_indices_; // maps capr[i] -> full cloud index
private:
    TreeDetectionParameters cfg_;
    double max_height_above_sensor = 8.;
    float z_slice_size_ = 1.0f; // 1m

    // TODO the naming is fucked up, the polar angle is actually the azimuth, and the azimuth is actually the elevation
    // float deltaA_ = 2.0; // 2.;  // azimuth
    // float deltaR_ = 0.1; // 0.2; // range
    // float deltaP_ = 1.0; // 1.5; // polar_angle

    float deltaA_ = 2.5; // the actual elevation
    float deltaR_ = 0.1; // range
    float deltaP_ = 1.5; // the actual azimuth

    // The Hesai XT-32 vertical FOV is −16deg to +15deg 
    //THIS WILL BE DIFFERENT WHEN ROTATE TO GRAVITY FRAME - THE NEW ONES ARE ESTIMATED BY THE SYSTEM 
    float min_azimuth_ = -16.0 * M_PI / 180;
    float max_azimuth_ = 15.0 * M_PI / 180;
    int min_points_ = 5;

    float min_range_ = std::numeric_limits<float>::max();
    float max_range_ = std::numeric_limits<float>::min();
    int length_ = 0;
    int width_ = 0;
    int height_ = 0;
    const float margin = 1.0f * M_PI / 180.0f; // 1 degree
};

inline bool compare_cluster(std::pair<int, int> a, std::pair<int, int> b)
{
    return a.second > b.second;
} // upper sort

inline float Polar_angle_cal(float x, float y)
{
    float temp_tangle = 0;
    if (x == 0 && y == 0)
    {
        temp_tangle = 0;
    }
    else if (y >= 0)
    {
        temp_tangle = (float)atan2(y, x);
    }
    else if (y < 0)
    {
        temp_tangle = (float)atan2(y, x) + 2 * M_PI;
    }
    return temp_tangle;
}

struct TreeCluster
{
    int id;

    std::vector<int> indices;
    std::vector<int> inlier_indices;
    V3D centroid;
    V3D axis;
    // V3D dimensions;

    // V3D eigenvalues;
    double height;
    V3D min_pt; // bottom of cylinder extent
    V3D max_pt; // top of cylinder extent

    double circle_radius;
    double circle_variance;
    Eigen::Vector2d circle_center;
    V3D axis_point; // for a cilinder
    // bool good_circle = false;
    double circle_rmse;

    double verticality;

    // M3D covariance;

    //-------------------------------------------------
    int map_id = -1;
    // int observation_count = 0;
    //-------------------------------------------------
    V3D u;      // x-axis
    V3D v;      // y-axis
    // M3D R_cylinder;
};

inline TreeCluster transformTree(const TreeCluster &tree, const Sophus::SE3 &T_map_sensor)
{
    TreeCluster out = tree;

    M3D R = T_map_sensor.so3().matrix();
    out.centroid = T_map_sensor * tree.centroid;
    out.min_pt = T_map_sensor * tree.min_pt;
    out.max_pt = T_map_sensor * tree.max_pt;

    out.axis = R * tree.axis;
    out.axis_point = T_map_sensor * tree.axis_point;
    out.circle_center = out.axis_point.head<2>();
    // out.covariance = R * tree.covariance * R.transpose();

    return out;
}

struct PCAResult
{
    V3D centroid;
    // V3D eigenvalues;
    M3D eigenvectors;
    // M3D covariance;
};

//----------------------------------------------------------------------
struct VoxelBucket
{
    std::vector<TreeCluster> cylinders;
    int capacity_;

    explicit VoxelBucket(int capacity) : capacity_(capacity)
    {
        cylinders.reserve(static_cast<size_t>(capacity_));
    }

    // true if an entry was aded or replaced, false if rejected.
    bool AddCylinder(const TreeCluster &tree, double radius_gate, double z_overlap_gate)
    {
        for (auto &existing : cylinders)
        {
            // bool overlap = std::min(existing.max_pt.z(), tree.max_pt.z()) > std::max(existing.min_pt.z(), tree.min_pt.z());
            bool overlap = abs(existing.axis_point.z() - tree.axis_point.z()) < z_overlap_gate;
            
            if(overlap)
            {
                bool same_radius = std::abs(existing.circle_radius - tree.circle_radius) < radius_gate;
                if(same_radius) 
                {
                    // Same cylinder - keep the better one
                    bool new_is_better = (tree.verticality > existing.verticality) || (tree.circle_rmse < existing.circle_rmse);

                    if (new_is_better)
                    {
                        int saved_id = existing.map_id;
                        existing = tree;
                        existing.map_id = saved_id;
                        return true;
                    }
                    return false;
                }
                else
                {
                    //different radius & overlap -> keep the one with smaller radius
                    if(existing.circle_radius > tree.circle_radius)
                    {
                        int saved_id = existing.map_id;
                        existing = tree;
                        existing.map_id = saved_id;
                        return true;
                    }
                    return false;
                }
            }
        }

        // append if there is space.
        if (static_cast<int>(cylinders.size()) < capacity_)
        {
            cylinders.push_back(tree);
        }
        return true;
    }
};

using Voxel_key = Eigen::Vector3i;

struct VoxelHash
{
    size_t operator()(const Voxel_key &voxel) const
    {
        const uint32_t *vec = reinterpret_cast<const uint32_t *>(voxel.data());
        return ((1 << 20) - 1) &
               (vec[0] * 73856093 ^
                vec[1] * 19349669 ^
                vec[2] * 83492791);
    }
};

struct LandmarkCorrespondence
{
    TreeCluster src;
    TreeCluster tgt;
    PointCloudXYZI::Ptr src_cloud_points;
    // double dist;
};

class CylinderHashMap
{
public:    
    explicit CylinderHashMap(double voxel_size,int block_capacity,double radius_gate, double z_overlap_gate, double max_range)
        : voxel_size_(voxel_size), block_capacity_(block_capacity), radius_gate_(radius_gate), z_overlap_gate_(z_overlap_gate), max_range_(max_range)
    {}

    void AddTrees(const std::vector<TreeCluster> &detections,const Sophus::SE3 &T_map_sensor);

    std::vector<LandmarkCorrespondence> getCorrespondences(const std::vector<TreeCluster> &detections,
        const Sophus::SE3 &T_map_sensor,double dist_gate,double radius_gate) const;

    void RemovePointsFarFromLocation(const V3D &origin);

    void VoxelDownsample(const PointCloudXYZI::Ptr &frame,PointCloudXYZI::Ptr &frame_out, double voxel_size);

    void publishMap(const double &time, const ros::Publisher &marker_pub_trees);

private:
    double voxel_size_;
    int block_capacity_;
    double radius_gate_, z_overlap_gate_;
    double max_range_;
    int next_map_id_ = 0;

    tsl::robin_map<Voxel_key, VoxelBucket, VoxelHash> map_;

    // XY only key: Z coordinate is always clamped to 0.
    Voxel_key xyVoxel(const V3D &p) const
    {
        return Voxel_key(
            static_cast<int>(std::floor(p.x() / voxel_size_)),
            static_cast<int>(std::floor(p.y() / voxel_size_)),
            0);
    }
};

class TreeDetector
{
public:
    TreeDetector() = delete;   //
    virtual ~TreeDetector() = default;
    explicit TreeDetector(ros::NodeHandle &nh, const TreeDetectionParameters &cfg_tree = TreeDetectionParameters{})
        : treeDetectionParam_(cfg_tree), ground_classification(cfg_tree), CVC_Cluster(cfg_tree),
            tree_map_(cfg_tree.voxel_size_tree_map, cfg_tree.TreeBucketCapacity, cfg_tree.r_gate, cfg_tree.z_overlap_gate, cfg_tree.max_range)
    {
        marker_pub_trees = nh.advertise<visualization_msgs::MarkerArray>(
            "/tree_map/markers", 1, /*latch=*/true);
        marker_pub_src_trees = nh.advertise<visualization_msgs::MarkerArray>(
            "/tree_da/markers", 1, true);
        src_cluster_points = nh.advertise<sensor_msgs::PointCloud2>("/tree_da/points", 10);

        marker_pub_cylinder = nh.advertise<visualization_msgs::MarkerArray>("cluster_boxes_cylinder", 1);
        marker_pub_cirlces = nh.advertise<visualization_msgs::MarkerArray>("cluster_boxes_circle", 1);
    }

    void extractLinearClusters(PointCloud::Ptr &cloud, const std::unordered_map<int, std::vector<int>> &cluster_to_indices, const M3D &R_gravity_inv);

    PCAResult computePCA(const PointCloud::Ptr &cloud, const std::vector<int> &indices);
    bool validateCluster(const PointCloud::Ptr &cloud, int cluster_id, const std::vector<int> &indices, TreeCluster &tree);
    bool FitCircleRANSAC(PointCloud::Ptr slice, Eigen::Vector2d &center, double &radius, double &variance, double &rmse, std::vector<int> &inlier_indices);
    void publishClusterBoxes(ros::Publisher &marker_pub_, ros::Publisher &marker_pub_cirlces,
                             const std::vector<TreeCluster> &valid_trees, const Sophus::SE3 &global_pose, const double &lidar_end_time, const M3D &R_gravity_align);

    void detect(PointCloud::Ptr &inputCloud, const M3D &R_imu_world, const M3D &R_lidar_imu,
                 Sophus::SE3 &global_pose, double &lidar_end_time, bool debug = true)
    {
        cloud_in_lidar_frame_copy = PointCloudXYZI::Ptr(new PointCloudXYZI(*inputCloud));

        PointCloudXYZI::Ptr cloud_gravity_aligned(new PointCloudXYZI);
        cloud_gravity_aligned->points.resize(inputCloud->size());
        M3D R_gravity_align = R_imu_world * R_lidar_imu;
        M3D R_gravity_inv = R_gravity_align.inverse(); // use transpose here
#ifdef MP_EN
#pragma omp parallel for
#endif
        for (int i = 0; i < (int)inputCloud->size(); ++i)
        {
            const auto &p = inputCloud->points[i];
            V3D pt_lidar(p.x, p.y, p.z);
            V3D pt_aligned = R_gravity_align * pt_lidar;

            auto &out = cloud_gravity_aligned->points[i];
            out.x = pt_aligned.x();
            out.y = pt_aligned.y();
            out.z = pt_aligned.z();
            out.intensity = p.intensity;
            // out.ring      = p.ring;
            // out.time      = p.time;
        }
        cloud_gravity_aligned->height = 1;
        cloud_gravity_aligned->width = cloud_gravity_aligned->points.size();

        auto t0 = std::chrono::steady_clock::now();

        // ground detection -------------------------------------------------------
        ground_classification.detectGround(cloud_gravity_aligned); // ground 0, non-ground -1

        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        std::cout << "detectGround took: " << ms << " ms\n";

        // non ground clustering -------------------------------------------------
        // CVC_Cluster.process(*cloud_gravity_aligned, debug);
        CVC_Cluster.process_with_slices(*cloud_gravity_aligned, debug, treeDetectionParam_.z_slice_clustering);

        auto t2 = std::chrono::steady_clock::now();
        ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
        std::cout << "CVC_Cluster took: " << ms << " ms\n";

        //potential cylinders detection-------------------------------------------
        extractLinearClusters(cloud_gravity_aligned, CVC_Cluster.cluster_to_indices, R_gravity_inv);

        auto t3 = std::chrono::steady_clock::now();
        ms = std::chrono::duration<double, std::milli>(t3 - t2).count();
        std::cout << "extractValidTreeClusters took: " << ms << " ms\n";

        std::cout << "potential_Trees:" << valid_clusters.size() << std::endl;
        ms = std::chrono::duration<double, std::milli>(t3 - t0).count();
        std::cout << "Total runtime:" << ms << " ms\n"
                  << std::endl;

        if (marker_pub_src_trees.getNumSubscribers() != 0)
        {
            std::vector<LandmarkCorrespondence> da = findCorrespondences(global_pose, 0.5, 0.1);
            std::cout << "getCorrespondences with " << da.size() << " correspondences" << std::endl;

            visualization_msgs::MarkerArray ma;

            visualization_msgs::Marker del;
            del.action = visualization_msgs::Marker::DELETEALL;
            del.header.frame_id = "world";
            del.header.stamp = ros::Time().fromSec(lidar_end_time);
            ma.markers.push_back(del);

            for (int i = 0; i < da.size(); i++)
            {
                visualization_msgs::Marker circle;
                circle.header.frame_id = "world";
                circle.header.stamp = ros::Time().fromSec(lidar_end_time);
                circle.ns = "cluster_circles_map";
                circle.id = i;
                circle.type = visualization_msgs::Marker::LINE_STRIP;
                circle.action = visualization_msgs::Marker::ADD;

                circle.pose.position.x = 0.0;
                circle.pose.position.y = 0.0;
                circle.pose.position.z = 0.0;
                circle.pose.orientation.w = 1.0;

                circle.scale.x = 0.12; // line width

                circle.color.r = 1.0f;
                circle.color.g = 1.0f;
                circle.color.b = 1.0f;
                circle.color.a = .9f;

                circle.lifetime = ros::Duration(0);

                const auto &src = da[i].src; // this is still in lidar frame

                const int N = 36;
                // V3D pt_lidar(src.circle_center.x(),src.circle_center.y(),src.centroid.z());
                const V3D &pt_lidar = src.axis_point;
                V3D pt_gravity = R_gravity_align * pt_lidar;
                for (int k = 0; k <= N; ++k) // <= N to close the loop
                {
                    double angle = 2.0 * M_PI * k / N;
                    V3D pt_g(
                        pt_gravity.x() + src.circle_radius * std::cos(angle),
                        pt_gravity.y() + src.circle_radius * std::sin(angle),
                        pt_gravity.z()); // at centroid height

                    V3D pt_world = global_pose * (R_gravity_inv * pt_g);

                    geometry_msgs::Point p;
                    p.x = pt_world.x();
                    p.y = pt_world.y();
                    p.z = pt_world.z();
                    circle.points.push_back(p);
                }

                ma.markers.push_back(circle);
            }

            marker_pub_src_trees.publish(ma);

            if (src_cluster_points.getNumSubscribers() != 0)
            {
                PointCloudXYZI::Ptr combined(new PointCloudXYZI);
                for (auto &corr : da)
                {
                    *combined += *corr.src_cloud_points;
                }
                TransformPoints<PointType>(global_pose, combined);

                sensor_msgs::PointCloud2 msg;
                pcl::toROSMsg(*combined, msg);
                msg.header.frame_id = "world";
                msg.header.stamp = ros::Time().fromSec(lidar_end_time); // ros::Time::now();
                src_cluster_points.publish(msg);
            }
        }

        auto t4 = std::chrono::steady_clock::now();
        ms = std::chrono::duration<double, std::milli>(t4 - t3).count();
        std::cout << "getCorrespondences took: " << ms << " ms " << std::endl;

        // if (debug)
        {
#ifdef MP_EN
#pragma omp parallel for
#endif
            for (int i = 0; i < (int)inputCloud->size(); ++i)
            {
                inputCloud->points[i].intensity = cloud_gravity_aligned->points[i].intensity;

                // inputCloud->points[i].has_normal = cloud_gravity_aligned->points[i].has_normal;
                // inputCloud->points[i].nx = cloud_gravity_aligned->points[i].nx;
                // inputCloud->points[i].ny = cloud_gravity_aligned->points[i].ny;
                // inputCloud->points[i].nz = cloud_gravity_aligned->points[i].nz;
            }
        }
    }

    std::vector<LandmarkCorrespondence> findCorrespondences(const Sophus::SE3 &global_pose, double dist_gate, double radius_gate)
    {
        std::vector<LandmarkCorrespondence> da = tree_map_.getCorrespondences(valid_clusters,
                                                                              global_pose,
                                                                              dist_gate, //.5,   // dist_gate XY radius
                                                                              radius_gate);//0.1); // radius_gate radius diff

        for (auto &corr : da)
        {
            // const auto &indices = corr.src.indices;          //ALL THE POINTS FROM THE src scan
            const auto &indices = corr.src.inlier_indices;      //Only the inliers that were used to fit circle

            auto &dst_cloud = corr.src_cloud_points;
            dst_cloud.reset(new PointCloudXYZI);
            dst_cloud->reserve(indices.size());
            const auto &cloud = *cloud_in_lidar_frame_copy;
            for (const int idx : indices)
            {
                dst_cloud->emplace_back(cloud[idx]);
            }

            PointCloudXYZI::Ptr voxelized(new PointCloudXYZI);
            tree_map_.VoxelDownsample(dst_cloud, voxelized, 0.1);

            corr.src_cloud_points = voxelized;
        }

        return da;
    }

    void update(const M3D &R_imu_world, const M3D &R_lidar_imu, Sophus::SE3 &global_pose, double &lidar_end_time, bool debug = true)
    {
        if (marker_pub_cylinder.getNumSubscribers() != 0 || marker_pub_cirlces.getNumSubscribers() != 0)
        {
            M3D R_gravity_align = R_imu_world * R_lidar_imu;
            publishClusterBoxes(marker_pub_cylinder, marker_pub_cirlces, valid_clusters, global_pose, lidar_end_time, R_gravity_align);
        }

        tree_map_.AddTrees(valid_clusters, global_pose);

        if (marker_pub_trees.getNumSubscribers() != 0) // pub the map
            tree_map_.publishMap(lidar_end_time, marker_pub_trees);
    }

    GridMapGroundRemoval ground_classification;
    CVC CVC_Cluster;
    
    // TreeHashMap tree_map_;
    CylinderHashMap tree_map_;

    std::vector<TreeCluster> valid_clusters;
    ros::Publisher marker_pub_trees, marker_pub_src_trees, src_cluster_points;
    ros::Publisher marker_pub_cylinder, marker_pub_cirlces;
    PointCloudXYZI::Ptr cloud_in_lidar_frame_copy;

private:
    TreeDetectionParameters treeDetectionParam_;
};

// #define old_tree_map
#ifdef old_tree_map

class TreeHashMap
{
public:
    TreeHashMap() {}

    void AddTrees(const std::vector<TreeCluster> &detections, const Sophus::SE3 &T_map_sensor);

    std::vector<LandmarkCorrespondence> getCorrespondences(const std::vector<TreeCluster> &detections, const Sophus::SE3 &T_map_sensor,
                                                           double dist_gate = .5,   // max xy dist
                                                           double radius_gate = 0.1 // max radius diff
    );

    const tsl::robin_map<Voxel_key, TreeCluster, VoxelHash> &map() const
    {
        return map_;
    }

    void VoxelDownsample(const PointCloudXYZI::Ptr &frame, PointCloudXYZI::Ptr &frame_out, const double &voxel_size)
    {
        tsl::robin_map<Voxel_key, PointType, VoxelHash> grid;
        grid.reserve(frame->size());
        frame_out->clear();
        for (const auto &point : frame->points)
        {
            Voxel_key voxel = Voxel_key(static_cast<int>(std::floor(point.x / voxel_size)),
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

    void publishMap(const double &time, const ros::Publisher &marker_pub_trees)
    {
        visualization_msgs::MarkerArray ma;

        visualization_msgs::Marker del;
        del.action = visualization_msgs::Marker::DELETEALL;
        del.header.frame_id = "world";
        del.header.stamp = ros::Time().fromSec(time);
        ma.markers.push_back(del);

        int k = 0;
        for (const auto &[key, entry] : map_)
        {
            k++;
            (void)key;

            // Circle marker
            {
                visualization_msgs::Marker circle;
                circle.header.frame_id = "world";
                circle.header.stamp = ros::Time().fromSec(time);
                circle.ns = "cluster_circles_map";
                circle.id = k;
                circle.type = visualization_msgs::Marker::LINE_STRIP;
                circle.action = visualization_msgs::Marker::ADD;

                circle.pose.position.x = 0.0;
                circle.pose.position.y = 0.0;
                circle.pose.position.z = 0.0;
                circle.pose.orientation.w = 1.0;

                circle.scale.x = 0.09; // line width

                circle.color.r = 0.0f;
                circle.color.g = 1.0f;
                circle.color.b = 0.0f;
                circle.color.a = 1.f;

                circle.lifetime = ros::Duration(0);

                // Approximate circle with N line segments in gravity-aligned XY plane,
                const int N = 36;
                const V3D &pt_lidar = entry.axis_point;
                for (int k = 0; k <= N; ++k) // <= N to close the loop
                {
                    double angle = 2.0 * M_PI * k / N;
                    // V3D pt_world(
                    //     entry.circle_center.x() + entry.circle_radius * std::cos(angle),
                    //     entry.circle_center.y() + entry.circle_radius * std::sin(angle),
                    //     entry.centroid.z()); // draw at centroid height

                    // this visualization assumes that tree is mostly vertical (TODO: to visualize better here transform to pca axis first)
                    // add circles there, then transform back for visualization
                    V3D pt_world(
                        pt_lidar.x() + entry.circle_radius * std::cos(angle),
                        pt_lidar.y() + entry.circle_radius * std::sin(angle),
                        pt_lidar.z()); // draw at centroid height

                    geometry_msgs::Point p;
                    p.x = pt_world.x();
                    p.y = pt_world.y();
                    p.z = pt_world.z();
                    circle.points.push_back(p);
                }

                ma.markers.push_back(circle);
            }

            // Text label: id + observation count
            if (false)
            {
                visualization_msgs::Marker m;
                m.header.frame_id = "world";
                m.header.stamp = ros::Time().fromSec(time);
                m.ns = "labels";
                m.id = entry.map_id;
                m.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
                m.action = visualization_msgs::Marker::ADD;

                m.pose.position.x = entry.centroid.x();
                m.pose.position.y = entry.centroid.y();
                m.pose.position.z = entry.centroid.z() + entry.height + 0.3;
                m.pose.orientation.w = 1.0;

                m.scale.z = 0.25; // text height
                m.color.r = m.color.g = m.color.b = 1.0f;
                m.color.a = 1.0f;

                // m.text = "T" + std::to_string(entry.map_id) + " (n=" + std::to_string(entry.observation_count) + ", r=" + std::to_string(entry.circle_radius).substr(0, 4) + "m)";

                m.lifetime = ros::Duration(0);
                ma.markers.push_back(m);
            }
        }
        std::cout << "Tree map has " << k << " trees" << std::endl;

        marker_pub_trees.publish(ma);
    }

private:
    double voxel_size_ = 0.5; //
    int next_map_id_ = 0;

    tsl::robin_map<Voxel_key, TreeCluster, VoxelHash> map_;

    void RemovePointsFarFromLocation(const V3D &origin);

    Voxel_key pointToVoxel(const V3D &p)
    {
        return Voxel_key(static_cast<int>(std::floor(p.x() / voxel_size_)),
                         static_cast<int>(std::floor(p.y() / voxel_size_)),
                         static_cast<int>(std::floor(p.z() / voxel_size_)));
    }
};

#endif