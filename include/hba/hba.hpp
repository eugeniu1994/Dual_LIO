#pragma once

#include "hba/voxel_plane_factor.hpp"

#include <gtsam/geometry/Pose3.h>

#include <cstdint>
#include <string>
#include <vector>

namespace hba
{
    enum class VoxelMode
    {
        Cluster, // summarized as a cluster (mean + covariance). Submaps use centroids.
        FirstPoint, //first point per leaf
    };

    struct Config //some default params.  this will be taken from the config file 
    {
        VoxelMode mode = VoxelMode::Cluster;
        double min_range = 1.0, max_range = 30.0; 

        double scan_leaf = 0.1;              
        double ba_voxel = 1.0;                
        int max_points_per_voxel_node = 5;   
        int min_points_per_voxel = 10;      
        double submap_leaf = 0.5;            
        double voxel_scale = 1.1;             
        double voxel_multiplier = 1.0;        

        double first_point_leaf = 0.5;        
        int first_point_min_points = 4;     

        int min_nodes_per_voxel = 2;         
        int max_nodes_per_voxel = 64;        
        double max_planarity = 0.04;          


        VoxelPlaneFactor::Model factor_model = VoxelPlaneFactor::Model::PointToPlane;
        double plane_sigma = 0.03; 
        double point_var = 0.001;  
        bool p2plane_fixed_plane = false; 
        double huber_k = 1.0;      


        // window BA 
        int ba_iterations = 50;
        bool use_levenberg = true;     
        double odom_sigma_rot = 1.0;  
        double odom_sigma_trans = 1.0;


        // hierarchy
        int num_levels = 4; 
        int window = 10;
        int stride = 7;     
        int stop_size = 50; 
        int num_threads = 4;
        bool top_pairwise = true; 

// if the loop windows shoud be added
        bool loop_closures = true;
        int loop_max_level = 1;    
        double loop_radius = 2.0;   
        int max_loop_windows = 2000;

        // final graph
        double edge_sigma_rot = 0.005;  // hierarchy and loop edges 
        double edge_sigma_trans = 0.05;

        double top_sigma_rot = 1.0;    
        double top_sigma_trans = 1.0;  
        int pgo_iterations = 100;


        std::string work_dir; 
        bool verbose = true;
        void validate() const;
    };


    struct LevelParams
    {
        double ba_voxel;
        int max_points_per_voxel_node;
        int min_points_per_voxel;
        double submap_leaf;  
        bool submap_centroid; 
    };
    LevelParams levelParams(const Config &config, int level);


    struct Scan
    {
        std::int64_t id = -1;
        double time = 0.0;  //the end scan time 
        gtsam::Pose3 pose; // T_world_lidar,  the imu extrinsic is added later
        std::string cloud_path;
    };

    // A node of the hierarchy-> a scan (level)/submap (level).
    struct Node
    {
        std::size_t id = 0;
        int level = 0;
        gtsam::Pose3 pose; // T_world_node
        std::string cloud_path;
    };

    struct Edge
    {
        std::size_t parent = 0;
        std::size_t child = 0;
        gtsam::Pose3 T_parent_child;
        bool loop = false; 
    };

    struct Hierarchy
    {
        std::vector<std::vector<Node>> levels; 
        std::vector<Edge> edges;
    };

    struct VoxelDebug
    {
        std::vector<V3D> points; 
        std::vector<int> voxel_index;        
        std::vector<VoxelPlaneFactor::Plane> planes;
    };

    struct WindowResult
    {
        std::vector<gtsam::Pose3> poses; 
        std::size_t voxels = 0;
        std::size_t points = 0;
        double initial_error = 0.0, final_error = 0.0;
        int iterations = 0;
        bool ok = false;
    };


    // Range-crop 
    std::vector<Node> prepareScans(const std::vector<Scan> &scans, const Config &config);

    // solve voxel-plane BA over nodes
    WindowResult solveWindow(const std::vector<const Node *> &nodes, std::size_t anchor, const LevelParams &params,
                             const Config &config, VoxelDebug *debug = nullptr);

    // create the hierarchy 
    Hierarchy buildHierarchy(const std::vector<Node> &scans, const Config &config);

    // top level opt
    void optimizeTopLevel(Hierarchy &hierarchy, const Config &config);

    //final graph optimization,  with odom, voxel factors, and loop edges
    void solvePoseGraph(Hierarchy &hierarchy, const Config &config);


    
    // hierarchy -> top BA -> pose graph. 
    Hierarchy runHierarchicalPass(std::vector<Node> &scans, const Config &config);

    //ONe BA problem
    WindowResult runFullPass(std::vector<Node> &scans, const Config &config, VoxelDebug *debug = nullptr);

} 
