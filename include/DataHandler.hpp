#ifndef USE_DATAHANDLER_VUX_H1
#define USE_DATAHANDLER_VUX_H1

#define PCL_NO_PRECOMPILE

#include <omp.h>
#include <iostream>
#include <thread>
#include <math.h>
#include <csignal>
#include <unistd.h>
#include <ros/ros.h>

#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rosbag/message_instance.h>
#include <mutex>

#include <utils.h>
#include "Estimator.hpp"

#include "VoxelHashMap.hpp"
#ifdef BUILD_WITH_TREES
#include "cloudProcessing.hpp"
#endif

#ifdef BUILD_LIVOX
    #include <livox_ros_driver/CustomMsg.h>
#endif


class DataHandler
{
public:
    ros::NodeHandle nh;

    enum LiDAR_Type
    {
        Hesai = 0,
        VLS128 = 1,
        Ouster = 2,
        Livox = 3,
        Unknown = -1
    };

    std::string lid_topic, imu_topic, gnss_topic;
    std::mutex mutex_lock;

    bool time_sync_en = false, extrinsic_est_en = false;

    double time_diff_lidar_to_imu = 0.0, GNSS_IMU_calibration_distance = 10., lidar_tod = 0.0;
    double last_timestamp_lidar = 0, last_timestamp_imu = -1.0, last_timestamp_gnss = -1.0;
    double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
    double filter_size_surf_min = 0;
    double lidar_end_time = 0, first_lidar_time = 0.0;
    int feats_down_size = 0, NUM_MAX_ITERATIONS = 0;
    bool lidar_status = false;
    bool lidar_pushed, flg_first_scan = true, als2mls_saved = false, gnss2mls_saved = false;
    bool scan_pub_en = false, dense_pub_en = false, map_init = false;

    double timediff_lidar_wrt_imu = 0.0;
    bool timediff_set_flg = false;

    double _first_lidar_time = 0., _first_imu_time = 0.;
    bool _lidar_init = false, _imu_init = false;

    double lidar_mean_scantime = 0.0;
    int scan_id = 0;
    double min_dist = 2., max_dist = 100., max_map_radius = 100.;
    double max_dist_sq, min_dist_sq;
    bool gnss_init = false, save_clouds = false, save_poses = false;
    std::string poseSavePath = "", postprocessed_gnss_path = "", save_clouds_traj_name = "";
    bool use_ppk_gnss = false;
    int point_step = 1;
    bool use_als_update = false;

    Sophus::SE3 rel_se3;
    V3D abs_std_pos_m, abs_std_rot_deg, rel_std_pos_m, rel_std_rot_deg;
    Sophus::SE3 last_trigger = Sophus::SE3(), ppk_se3 = Sophus::SE3();

    // ALS
    bool downsample = false;
    int closest_N_files = 4;
    std::string folder_root = "";

    bool use_gnss = false;

    std::vector<double> extrinT_LiDAR2IMU, extrinR_LiDAR2IMU, extrinsic_T_GNSS2IMU;
    std::vector<double> extrinT_VUX2IMU, extrinR_VUX2IMU;

    V3D Lidar_T_wrt_IMU, GNSS_T_wrt_IMU, t_vux2mls;
    M3D Lidar_R_wrt_IMU, R_vux2mls;
    Sophus::SE3 Lidar_wrt_IMU;

    double first_point_time_;

    std::deque<double> time_buffer;
    std::deque<PointCloudXYZI::Ptr> lidar_buffer;
    std::deque<sensor_msgs::PointCloud2::ConstPtr> original_lidar_msgs;
    std::deque<sensor_msgs::Imu::ConstPtr> imu_buffer;
    std::deque<gps_common::GPSFix::ConstPtr> gps_buffer;

    PointCloudXYZI::Ptr featsFromMap, feats_undistort, feats_down_body, feats_down_world;
    pcl::VoxelGrid<PointType> downSizeFilterSurf;

    //these need to be tested 
    double keyframe_translation_thresh = 1.0;  // meters
    double keyframe_rotation_thresh_deg = 5.0; // degrees

    VoxelHashMap filterSearchGrid;
#ifdef BUILD_WITH_TREES
    TreeDetectionParameters tree_cfg;
#endif

    MeasureGroup Measures;
    MAP_ estimator_;

    state state_point;
    V3D pos_lid;
    Sophus::SE3 last_keyframe_pose;
    nav_msgs::Odometry odomAftMapped, odomGPS;

    LiDAR_Type lidar_type = DataHandler::Hesai; // Member variable to hold the LIDAR type
    std::string bag_file = "", vux_path = "";

    bool is_online = false;

    std::mutex mtx_buffer;      
    
    template <typename T>
    void set_posestamp(T &out)
    {
        out.pose.position.x = state_point.pos(0);
        out.pose.position.y = state_point.pos(1);
        out.pose.position.z = state_point.pos(2);

        auto q_ = Eigen::Quaterniond(state_point.rot.matrix());
        out.pose.orientation.x = q_.coeffs()[0];
        out.pose.orientation.y = q_.coeffs()[1];
        out.pose.orientation.z = q_.coeffs()[2];
        out.pose.orientation.w = q_.coeffs()[3];
    }

    DataHandler(ros::NodeHandle &nh_)
    {
        nh = nh_;
        featsFromMap.reset(new PointCloudXYZI());
        feats_undistort.reset(new PointCloudXYZI());
        feats_down_body.reset(new PointCloudXYZI());
        feats_down_world.reset(new PointCloudXYZI());

        nh.param<bool>("publish/scan_publish_en", scan_pub_en, true);
        nh.param<bool>("publish/dense_publish_en", dense_pub_en, true);
        nh.param<int>("mapping/max_iteration", NUM_MAX_ITERATIONS, 4);
        nh.param<std::string>("common/lid_topic", lid_topic, "/hesai/pandar");
        nh.param<std::string>("common/imu_topic", imu_topic, "/imu/data_raw");
        nh.param<std::string>("common/gnss_topic", gnss_topic, "/gps/gps");
        nh.param<bool>("common/time_sync_en", time_sync_en, false);
        nh.param<double>("common/time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        nh.param<double>("common/lidar_tod", lidar_tod, 0.0);

        nh.param<double>("mapping/filter_size_surf", filter_size_surf_min, 0.5);

        nh.param<double>("mapping/keyframe_translation_thresh", keyframe_translation_thresh, 0.2);
        nh.param<double>("mapping/keyframe_rotation_thresh_deg", keyframe_rotation_thresh_deg, 1.0);

        nh.param<double>("mapping/gyr_cov", gyr_cov, 0.1);
        nh.param<double>("mapping/acc_cov", acc_cov, 0.1);
        nh.param<double>("mapping/b_gyr_cov", b_gyr_cov, 0.0001);
        nh.param<double>("mapping/b_acc_cov", b_acc_cov, 0.0001);

        nh.param<int>("preprocess/point_step", point_step, 1);

        int tmp_lidar_type = 0;
        nh.param<int>("preprocess/lidar_type", tmp_lidar_type, 0);
        if (tmp_lidar_type >= Hesai && tmp_lidar_type <= Livox)
        {
            lidar_type = static_cast<LiDAR_Type>(tmp_lidar_type);
        }
        else
        {
            lidar_type = Unknown; // Handle invalid index
            std::cerr << "Invalid LIDAR type index: " << tmp_lidar_type << std::endl;
        }

        std::cout << "lidar_type:" << lidar_type << std::endl;
        nh.param<double>("preprocess/min_dist", min_dist, 1.0);
        nh.param<double>("preprocess/max_dist", max_dist, 100.);
        nh.param<double>("preprocess/max_map_radius", max_map_radius, 100.);
        max_dist_sq = max_dist * max_dist, min_dist_sq = min_dist * min_dist;
        nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en, true);

        nh.param<bool>("Multisensor_fusion/use_als_update", use_als_update, false);
        nh.param<bool>("Multisensor_fusion/use_trees", use_trees, false);

        nh.param<double>("mapping/planarity_threshold", planarity_threshold, 0.04);
        nh.param<bool>("mapping/world_orientation", world_orientation, true);
        nh.param<std::vector<double>>("common/extrinsic_T", extrinT_LiDAR2IMU, std::vector<double>());
        nh.param<std::vector<double>>("common/extrinsic_R", extrinR_LiDAR2IMU, std::vector<double>());
        Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT_LiDAR2IMU);
        Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR_LiDAR2IMU);
        Lidar_wrt_IMU = Sophus::SE3(Lidar_R_wrt_IMU, Lidar_T_wrt_IMU);

        nh.param<double>("Multisensor_fusion/GNSS_IMU_calibration_distance", GNSS_IMU_calibration_distance, 10.0);

        nh.param<std::string>("Bag", bag_file, "");
        std::cout << "bag_file:" << bag_file << std::endl;

        nh.param("online", is_online, false);

        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        {
            filterSearchGrid.voxel_size_ = filter_size_surf_min;
            filterSearchGrid.max_distance_ = max_map_radius;
            filterSearchGrid.max_points_per_voxel_ = NUM_MATCH_POINTS;

            //to be tested - the amount of poitns per voxel
            // filterSearchGrid.max_points_per_voxel_ = 10;// 2.0 *NUM_MATCH_POINTS;
        }

#ifdef BUILD_WITH_TREES
        // Ground segmentation
        nh.param<double>("ground/resolution", tree_cfg.resolution, 0.3);
        nh.param<double>("ground/ground_low_thr", tree_cfg.ground_low_thr, -0.10);
        nh.param<double>("ground/ground_high_thr", tree_cfg.ground_high_thr, 0.20);
        nh.param<int>("ground/min_points_in_cell", tree_cfg.min_points_in_cell, 2);
        nh.param<double>("ground/max_ground_height", tree_cfg.max_ground_height, -0.5);
        nh.param<bool>("ground/use_median_filter", tree_cfg.use_median_filter, false);
        tree_cfg.range = max_dist / 2;

        // Clustering
        nh.param<float>("Clustering/deltaA_", tree_cfg.deltaA_, 2.5f);
        nh.param<float>("Clustering/deltaR_", tree_cfg.deltaR_, 0.1f);
        nh.param<float>("Clustering/deltaP_", tree_cfg.deltaP_, 1.5f);
        nh.param<double>("Clustering/z_slice_clustering", tree_cfg.z_slice_clustering, 1.0);
        nh.param<double>("Clustering/max_height_above_sensor", tree_cfg.max_height_above_sensor, 8.0);

        // Cylinder / Tree detection
        nh.param<double>("Cylinder/maxRadiusTree_", tree_cfg.maxRadiusTree_, 0.5);
        nh.param<double>("Cylinder/minRadiusTree_", tree_cfg.minRadiusTree_, 0.05);
        nh.param<double>("Cylinder/RANSAC_DistanceThreshold", tree_cfg.RANSAC_DistanceThreshold, 0.05);
        nh.param<double>("Cylinder/minHeightTree_", tree_cfg.minHeightTree_, 0.3);
        nh.param<double>("Cylinder/min_z_tree", tree_cfg.min_z_tree, -1.0);

        nh.param<int>("Cylinder/minNumPointsTree_", tree_cfg.minNumPointsTree_, 20);
        nh.param<double>("Cylinder/minEigenVectorAlignment_", tree_cfg.minEigenVectorAlignment_, 0.8);

        nh.param<double>("Cylinder/voxel_size_tree_map", tree_cfg.voxel_size_tree_map, 0.5);
        nh.param<double>("Cylinder/TreeBucketCapacity", tree_cfg.TreeBucketCapacity, 5.0);
        nh.param<double>("Cylinder/r_gate", tree_cfg.r_gate, 0.05);
        nh.param<double>("Cylinder/z_overlap_gate", tree_cfg.z_overlap_gate, 0.4);
        nh.param<double>("Cylinder/max_range", tree_cfg.max_range, 100.0);

        nh.param<double>("Cylinder/max_circle_rmse", tree_cfg.max_circle_rmse, 99999.);

#endif

#ifdef INTEGRATE_VUX
        nh.param<std::vector<double>>("vux_scanner/extrinsic_T", extrinT_VUX2IMU, std::vector<double>());
        nh.param<std::vector<double>>("vux_scanner/extrinsic_R", extrinR_VUX2IMU, std::vector<double>());
        t_vux2mls << VEC_FROM_ARRAY(extrinT_VUX2IMU);
        R_vux2mls << MAT_FROM_ARRAY(extrinR_VUX2IMU);
        nh.param<std::string>("vux_scanner/path", vux_path, "");
#endif

        // ALS
        nh.param<bool>("Multisensor_fusion/downsample", downsample, false);
        nh.param<bool>("Multisensor_fusion/use_gnss", use_gnss, false);
        nh.param<int>("Multisensor_fusion/closest_N_files", closest_N_files, 4);
        nh.param<std::string>("Multisensor_fusion/als_path", folder_root, "");

        nh.param<bool>("publish/save_poses", save_poses, false);
        nh.param<bool>("publish/save_clouds", save_clouds, false);
        nh.param<std::string>("publish/poseSavePath", poseSavePath, "");
        nh.param<std::string>("publish/save_clouds_traj_name", save_clouds_traj_name, "");

        if (save_poses || save_clouds)
        {
            if (poseSavePath.empty())
            {
                save_poses = false;
                std::cout << "\033[31mposeSavePath is empty, set a proper path\033[0m" << std::endl;
            }
            else
            {
                // Check if directory exists
                struct stat info;
                if (stat(poseSavePath.c_str(), &info) != 0 || !(info.st_mode & S_IFDIR))
                {
                    save_poses = false;
                    std::cout << "\033[31mDirectory does not exist: " << poseSavePath << "\033[0m" << std::endl;
                }
                else
                {
                    std::cout << "\033[32mSave the poses to: " << poseSavePath << "\033[0m" << std::endl;
                }
            }
            namespace fs = boost::filesystem;

            fs::path dir(poseSavePath);

            if (!fs::exists(dir))
            {
                throw std::runtime_error("DataHandler.hpp ERROR: Directory does not exist: " + poseSavePath);
            }
            if (!fs::is_directory(dir))
            {
                throw std::runtime_error("DataHandler.hpp ERROR: Path exists but is not a directory: " + poseSavePath);
            }
            std::cout << "[INFO] Directory exists: " << poseSavePath << std::endl;

            // Create Hesai subdirectory if it doesn't exist
            fs::path hesaiDir = dir / "Hesai";

            if (!fs::exists(hesaiDir))
            {
                if (!fs::create_directory(hesaiDir))
                {
                    throw std::runtime_error("DataHandler.hpp ERROR: Failed to create directory: " + hesaiDir.string());
                }

                std::cout << "[INFO] Created directory: " << hesaiDir.string() << std::endl;
            }
            std::cout << "[INFO] Hesai directory: " << hesaiDir.string() << std::endl;
        }

        nh.param<std::string>("Multisensor_fusion/postprocessed_gnss_path", postprocessed_gnss_path, "");

        if (postprocessed_gnss_path.empty())
        {
            use_ppk_gnss = false;
            std::cout << "\033[31mpostprocessed_gnss_path is empty, set a proper path to use ppk gnss\033[0m" << std::endl;
        }
        else
        {
            use_ppk_gnss = true;
        }
    };

    ~DataHandler() {};

    void msg2cloud(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out);
    void pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg);
    void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in);
    bool gps_cbk(const gps_common::GPSFix::ConstPtr &msg);

    bool sync_packages(MeasureGroup &meas);
    void pointBodyToWorld(PointType const *const pi, PointType *const po);
    void pointBodyLidarToIMU(PointType const *const pi, PointType *const po);
    void local_map_update();
    void publish_frame_world(const ros::Publisher &pubLaserCloudFull_);
    void publish_frame_body(const ros::Publisher &pubLaserCloudFull_);
    void publish_frame_debug(const ros::Publisher &pubLaserCloudFrame_, const PointCloudXYZI::Ptr &frame_);
    void publish_map(const ros::Publisher &pubLaserCloudMap);
    void publish_map2(const ros::Publisher &pubLaserCloudMap, const PointCloudXYZI::Ptr &cloud);
    void publish_odometry(const ros::Publisher &pubOdomAftMapped);
    void publish_transform(const Sophus::SE3 &T, const double &time, const std::string &from, const std::string &to);

    bool Voxelize_Scan();

    void Subscribe();
    void SubscribeOnline();
    void SaveClouds();

    #ifdef BUILD_LIVOX
    void livox_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg);
    #endif

    void PublishArrowMarker(ros::Publisher &_pub, const Sophus::SE3 &pose_in_map, const V3D &vec, double time,
                        const std::string &ns, double r, double g, double b, double length_scale);

    void Test();
};

#endif