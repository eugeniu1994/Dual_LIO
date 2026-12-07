

#include "DataHandler.hpp"

#include "IMU.hpp"
#include "GNSS.hpp"

#ifdef USE_ALS
#include "ALS.hpp"
#include <liblas/liblas.hpp>
#endif
#include <chrono>

void DataHandler::publish_frame_world(const ros::Publisher &pubLaserCloudFull_)
{
    PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

#ifdef MP_EN
#pragma omp parallel for
#endif
    for (int i = 0; i < size; i++)
    {
        pointBodyToWorld(&laserCloudFullRes->points[i],
                         &laserCloudWorld->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "world";
    pubLaserCloudFull_.publish(laserCloudmsg);
}

bool DataHandler::Voxelize_Scan()
{
    filterSearchGrid.VoxelDownsample(feats_undistort, feats_down_body, filterSearchGrid.voxel_size_);
    feats_down_size = feats_down_body->points.size();
    if (feats_down_size < 5)
    {
        ROS_WARN("No feats_down_body point, skip this scan!\n");
        std::cout << "feats_undistort:" << feats_undistort->size() << std::endl;
        std::cout << "feats_down_body:" << feats_down_size << std::endl;
        return false;
    }
    return true;
}

int scan_id = 0;

void DataHandler::local_map_update()
{
    Sophus::SE3 map_pose = Sophus::SE3(state_point.rot, state_point.pos) * Lidar_wrt_IMU;

    // #ifdef MP_EN
    // #pragma omp parallel for
    // #endif
    //     for (int i = 0; i < feats_down_body->size(); ++i)
    //     {
    //         // feats_down_body->points[i].intensity = scan_id;
    //         feats_down_body->points[i].intensity = scan_id * ((float)rand() / RAND_MAX);
    //     }

    filterSearchGrid.Update(feats_down_body, map_pose);
}

void DataHandler::pointBodyToWorld(PointType const *const pi, PointType *const po)
{
    V3D p_body(pi->x, pi->y, pi->z);

    V3D p_global(state_point.rot.matrix() * (state_point.offset_R_L_I.matrix() * p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
    po->time = pi->time;
    po->ring = pi->ring;

    // po->has_normal = pi->has_normal;
    // po->nx = pi->nx;
    // po->ny = pi->ny;
    // po->nz = pi->nz;
    // po->var = pi->var;

    // po->x_i = pi->x_i;
    // po->y_i = pi->y_i;
    // po->z_i = pi->z_i;
    // po->scan_id = pi->scan_id;
}

volatile bool flg_exit = false;
void SigHandle(int sig)
{
    ROS_WARN("Caught signal %d, stopping...", sig);
    flg_exit = true; // Set the flag to stop the loop
}


void DataHandler::PublishArrowMarker(ros::Publisher &_pub, const Sophus::SE3 &pose_in_map, const V3D &vec, double time,
                        const std::string &ns, double r, double g, double b, double length_scale)
{
    if (!_pub || _pub.getNumSubscribers() == 0)
        return;

    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = ros::Time().fromSec(time);
    marker.ns = ns;
    marker.id = 0;
    marker.type = visualization_msgs::Marker::ARROW;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.15; marker.scale.y = 0.10; marker.scale.z = 0.15;
    marker.color.r = r; marker.color.g = g; marker.color.b = b; marker.color.a = 1.0;

    const V3D p = pose_in_map.translation();
    geometry_msgs::Point s, e;
    s.x = p.x(); s.y = p.y(); s.z = p.z();
    e.x = p.x() + vec.x() * length_scale;
    e.y = p.y() + vec.y() * length_scale;
    e.z = p.z() + vec.z() * length_scale;
    marker.points.push_back(s);
    marker.points.push_back(e);
    _pub.publish(marker);
}

void DataHandler::Subscribe()
{
    std::cout << "--------------------Subscribe reading the data from the bag file------------------------" << std::endl;
    std::cout << std::fixed << std::setprecision(12);
    std::cerr << std::fixed << std::setprecision(12);

    std::shared_ptr<IMU_Class> imu_obj(new IMU_Class());
    std::shared_ptr<GNSS> gnss_obj(new GNSS());
    Sophus::SE3 Lidar_wrt_IMU = Sophus::SE3(Lidar_R_wrt_IMU, Lidar_T_wrt_IMU);

    imu_obj->set_param(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU, V3D(gyr_cov, gyr_cov, gyr_cov), V3D(acc_cov, acc_cov, 10. * acc_cov),
                       V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov), V3D(b_acc_cov, b_acc_cov, 10. * b_acc_cov));
    gnss_obj->set_param(GNSS_IMU_calibration_distance);

#ifdef USE_ALS
    bool als_integrated = false; // it will be modified later
    double voxel_leaf_for_ALS = filter_size_surf_min;
    bool voxelize_ALS = downsample;
    if (downsample) // is dense ALS
    {
    }
    else
    {
        voxel_leaf_for_ALS = 0.1; // small voxel for Sparse als data - take this from param too
        // voxelization should be done to avoid double same point
        voxelize_ALS = true; // force voxelization,
        std::cout << "Sparse ALS, voxelize with " << voxel_leaf_for_ALS << " m" << std::endl;
    }
    std::shared_ptr<ALS_Handler> als_obj = std::make_shared<ALS_Handler>(folder_root, voxelize_ALS, closest_N_files, voxel_leaf_for_ALS);
    ros::Publisher pubLaserALSMap = nh.advertise<sensor_msgs::PointCloud2>("/ALS_map", 1000);
#else
    bool als_integrated = true;
#endif

    ros::Publisher pub_loops = nh.advertise<visualization_msgs::Marker>("loop_closure_edges", 1);
    ros::Publisher pub_points = nh.advertise<visualization_msgs::Marker>("trajectory_points", 1);
    ros::Publisher lc_map_pub = nh.advertise<sensor_msgs::PointCloud2>("loop_closure_map", 1);

#ifdef BUILD_WITH_TREES
    TreeDetector treeDetector(nh, tree_cfg);
#endif

    ros::Publisher pubLaserCloudFull = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 10);
    ros::Publisher pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>("/Laser_map", 10);
    ros::Publisher pubOdomAftMapped = nh.advertise<nav_msgs::Odometry>("/Odometry", 10);
    ros::Publisher pubLaserCloudDebug = nh.advertise<sensor_msgs::PointCloud2>("/cloud_debug", 10);
    ros::Publisher pubLaserCloudDebug2 = nh.advertise<sensor_msgs::PointCloud2>("/cloud_debug2", 10);
    ros::Publisher acceleration_marker_pub = nh.advertise<visualization_msgs::Marker>("/acceleration_marker", 1);

    // ros::Publisher debugOdom = nh.advertise<nav_msgs::Odometry>("/Odometry_debug", 10);

    // debug publishers
    ros::Publisher pub_mls_normals = nh.advertise<visualization_msgs::Marker>("mls_normals", 1);
    ros::Publisher pub_mls_dual_normals = nh.advertise<visualization_msgs::Marker>("mls_dual_normals", 1);
    ros::Publisher pub_als_normals = nh.advertise<visualization_msgs::Marker>("als_normals", 1);
    ros::Publisher pub_lc_normals = nh.advertise<visualization_msgs::Marker>("lc_normals", 1);

    ros::Publisher graph_marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/pose_graph_markers", 1);

    Sophus::SE3 curr_mls, prev_mls;

    std::cout << "\n\nStart reading:" << bag_file << " bag file\n\n"
              << std::endl;

    std::vector<std::string> topics{lid_topic, imu_topic, gnss_topic};
    std::vector<std::string> bag_files = expandBagPattern(bag_file);
    std::cout << "bag_files:" << bag_files.size() << std::endl;
    if (bag_files.size() == 0)
    {
        std::cerr << "Error: Bag file does not exist or is not accessible: " << bag_file << std::endl;
        return;
    }
    for (auto &f : bag_files)
        std::cout << "Matched: " << f << std::endl;

    std::vector<std::shared_ptr<rosbag::Bag>> bags;
    for (const auto &file : bag_files)
    {
        auto bag = std::make_shared<rosbag::Bag>();
        bag->open(file, rosbag::bagmode::Read);
        bags.push_back(bag);
        ROS_INFO_STREAM("Opened bag: " << file);
    }

    rosbag::View view;
    for (auto &b : bags)
    {
        view.addQuery(*b, rosbag::TopicQuery(topics));
    }

    signal(SIGINT, SigHandle); // Handle Ctrl+C (SIGINT)
    flg_exit = false;

    int iters = 0;
    double duration_time = 0;
    bool raw_GPS_status = false;
    // sensor_msgs::PointCloud2::ConstPtr lidar_msg;

    for (const rosbag::MessageInstance &m : view)
    {
        ros::spinOnce();
        if (flg_exit || !ros::ok())
            break;

        std::string topic = m.getTopic();
        if (topic == imu_topic)
        {
            sensor_msgs::Imu::ConstPtr imu_msg = m.instantiate<sensor_msgs::Imu>();
            if (imu_msg)
            {
                imu_cbk(imu_msg);
                continue;
            }
        }
        else if (topic == gnss_topic)
        {
            gps_common::GPSFix::ConstPtr gps_msg = m.instantiate<gps_common::GPSFix>();
            if (gps_msg)
            {
                raw_GPS_status = gps_cbk(gps_msg);
                continue;
            }
            else
            {
                raw_GPS_status = false;
            }
        }
        else if (topic == lid_topic)
        {
            // std::cout<<"lidar_type:"<<lidar_type<<std::endl;

            if (lidar_type == LiDAR_Type::Livox)
            {
#ifdef BUILD_LIVOX
                livox_ros_driver::CustomMsg::ConstPtr pcl_msg = m.instantiate<livox_ros_driver::CustomMsg>();
                if (pcl_msg)
                {
                    livox_cbk(pcl_msg);
                }
#else
                std::cerr << "\033[31m" << "[ERROR] Livox driver is not built. Please enable BUILD_LIVOX in CMakeLists.txt and rebuild the project." << "\033[0m \n"
                          << std::endl;
#endif
            }
            else
            {
                sensor_msgs::PointCloud2::ConstPtr pcl_msg = m.instantiate<sensor_msgs::PointCloud2>();
                if (pcl_msg)
                {
                    // if (save_clouds)
                    //{
                    //  lidar_msg = pcl_msg;
                    //}

                    pcl_cbk(pcl_msg);
                }
            }
        }

        if (!sync_packages(Measures))
            continue;

        double t00 = omp_get_wtime();
        scan_id++;

        
        if (raw_GPS_status)
        {
            gnss_obj->Process(gps_buffer, Measures.lidar_beg_time, state_point.pos);
        }
        else
        {
            std::cerr << "\033[33m" << "[WARNING] There is no raw GNSS signal " << "\033[0m \n"
                      << std::endl;
        }
        Sophus::SE3 gnss_pose = (gnss_obj->use_postprocessed_gnss) ? gnss_obj->postprocessed_gps_pose : gnss_obj->gps_pose;
        // gnss_pose.so3() = state_point.rot; // use the MLS orientation
        publish_transform(gnss_pose, lidar_end_time, "world", "GPSFix");

        double time_of_day_begin_scan = gnss_obj->tod;                                    // TOD begin scan
        double time_of_day_end_scan = gnss_obj->tod + Measures.lidar->points.back().time; // this is TOD at the end of the scan
        time_of_day_begin_scan = Measures.lidar_beg_time - gnss_obj->gps_to_ros_offset;
        time_of_day_end_scan = Measures.lidar_end_time - gnss_obj->gps_to_ros_offset;

        if (flg_first_scan)
        {
            first_lidar_time = Measures.lidar_beg_time;
            flg_first_scan = false;
            curr_mls = Sophus::SE3(state_point.rot, state_point.pos);
            prev_mls = curr_mls;
        
            continue;
        }


        //  undistort and provide initial guess
        imu_obj->Process(Measures, estimator_, feats_undistort);
        if (imu_obj->imu_need_init_)
        {
            std::cout << "IMU was not initialised " << std::endl;
            continue;
        }

        if (feats_undistort->empty() || (feats_undistort == NULL))
        {
            ROS_WARN("No feats_undistort point, skip this scan!\n");
            std::cout << "feats_undistort:" << feats_undistort->size() << std::endl;
            // throw std::runtime_error("NO points -> ERROR: check your data");
            continue;
        }
        state_point = estimator_.get_x();

#ifdef BUILD_WITH_TREES
        bool debug_trees = (pubLaserCloudFull.getNumSubscribers() != 0);
        if (use_trees)
        {
            // detect the potential clusters
            curr_mls = Sophus::SE3(state_point.rot, state_point.pos);
            Sophus::SE3 map_pose = curr_mls * Lidar_wrt_IMU;
            treeDetector.detect(feats_undistort, state_point.rot.matrix(), Lidar_wrt_IMU.so3().matrix(), map_pose, lidar_end_time, debug_trees);
        }
#endif

        if (!Voxelize_Scan())
        {
            throw std::runtime_error("NO feats_down_body points -> ERROR");
        }

        if (!map_init)
        {
            feats_down_size = feats_undistort->size();
            feats_down_world->resize(feats_down_size);

#ifdef MP_EN
#pragma omp parallel for
#endif
            for (int i = 0; i < feats_down_size; i++)
            {
                pointBodyToWorld(&(feats_undistort->points[i]), &(feats_down_world->points[i])); // transform to map coordinates
            }

            last_keyframe_pose = Sophus::SE3(state_point.rot, state_point.pos);

            Sophus::SE3 map_pose = last_keyframe_pose * Lidar_wrt_IMU;
            filterSearchGrid.Update(feats_down_body, map_pose);
            map_init = true;

            continue;
        }

        

#ifdef USE_ALS
        if (!als_obj->refine_als) // als was not setup
        {
            if (!als_obj->als_files_success)
            {
                als_integrated = true;
            }
            if (gnss_obj->GNSS_extrinsic_init && als_obj->als_files_success)
            {
                filterSearchGrid.grid_to_pc(*featsFromMap);
                als_obj->init(gnss_obj->origin_enu, gnss_obj->R_GNSS_to_MLS, featsFromMap);

                gnss_obj->updateExtrinsic(als_obj->R_to_mls); // use the scan-based refined rotation for GNSS
                als_obj->Update(Sophus::SE3(state_point.rot, state_point.pos));
                gnss_obj->als2mls_T = als_obj->als_to_mls;
            }
        }
        else // als was set up
        {
            if (use_als_update || pubLaserALSMap.getNumSubscribers() != 0)
            {
                if (als_obj->als_files_success)
                    als_obj->Update(Sophus::SE3(state_point.rot, state_point.pos));
            }

            als_integrated = true;
        }

        if (pubLaserALSMap.getNumSubscribers() != 0)
        {
            publish_map2(pubLaserALSMap, als_obj->als_cloud);
        }

        bool prior_als_available = als_integrated && use_als_update && als_obj->als_files_success;

        iters = estimator_.update(feats_undistort, NUM_MAX_ITERATIONS, extrinsic_est_en, feats_down_body, filterSearchGrid, &treeDetector,
                                  prior_als_available, als_obj->als_cloud, als_obj->localKdTree_map_als);
#endif

        iters = estimator_.update(feats_undistort, NUM_MAX_ITERATIONS, extrinsic_est_en, feats_down_body, filterSearchGrid, &treeDetector);

        state_point = estimator_.get_x();
        curr_mls = Sophus::SE3(state_point.rot, state_point.pos);

#ifdef BUILD_WITH_TREES
        // add detected clusters to map
        if (use_trees)
        {
            Sophus::SE3 map_pose = curr_mls * Lidar_wrt_IMU;
            treeDetector.update(state_point.rot.matrix(), Lidar_wrt_IMU.so3().matrix(), map_pose, lidar_end_time, debug_trees);
        }
#endif

        // estimator_.check_body_cov(feats_down_body, cloud_pub, covariance_pub);

        // Update the local map--------------------------------------------------
        feats_down_world->resize(feats_down_size);
        Sophus::SE3 relative_motion = last_keyframe_pose.inverse() * curr_mls;
        double translation = relative_motion.translation().norm();
        double rotation_deg = (Eigen::AngleAxisd(relative_motion.rotation_matrix()).angle()) * 180.0 / M_PI;
        bool updated_map = false;

        if (translation > keyframe_translation_thresh || rotation_deg > keyframe_rotation_thresh_deg) // || state_point.pos.norm() < keyframe_translation_thresh) //
        {
            local_map_update();
            last_keyframe_pose = curr_mls;
            updated_map = true;
        }

        publish_odometry(pubOdomAftMapped);
        PublishArrowMarker(acceleration_marker_pub, curr_mls, state_point.grav, lidar_end_time, "gravity", 1.0, 0.0, 0.0, 0.5);
        if (scan_pub_en)
        {
            if (pubLaserCloudFull.getNumSubscribers() != 0)
                publish_frame_world(pubLaserCloudFull);
        }

        if (pubLaserCloudMap.getNumSubscribers() != 0)
        {
            if (updated_map)
                filterSearchGrid.grid_to_pc(*featsFromMap);

            publish_map(pubLaserCloudMap);
        }

        double velocity = (prev_mls.translation() - curr_mls.translation()).norm() / 0.1;
        std::cout << "velocity:" << velocity << " (m/s)" << std::endl;
        if (velocity > 50) // max about 22 m/s for car 80 km/h
        {
            throw std::runtime_error("Registration: Crash detected, stop...");
        }

        prev_mls = curr_mls;

#ifdef debug_normals
        estimator_.PublishPlaneNormals(pub_mls_normals, pub_mls_dual_normals, pub_als_normals, pub_lc_normals, lidar_end_time, feats_down_body->size(), 1.0); // normal length in meters
#endif
        double t11 = omp_get_wtime();
        duration_time = (t11 - t00) * 1000;
        std::cout << "Mapping time(ms):  " << duration_time << ", feats_down_size: " << feats_down_size << ", iters:" << iters << ", lidar_end_time:" << lidar_end_time << "\n"
                  << std::endl;

        if (save_poses)
        {
#ifdef USE_ALS
            if (als_integrated)
            {
                if (!als2mls_saved)
                {
                    // save als_obj->als_to_mls refine transformation
                    std::ofstream foutG(poseSavePath + "als_to_mls.txt", std::ios::app);
                    // foutG.setf(std::ios::scientific, std::ios::floatfield);
                    foutG.setf(std::ios::fixed, std::ios::floatfield);
                    foutG.precision(20);
                    foutG << als_obj->als_to_mls.translation().transpose() << "\n"; //"Position: " <<
                    foutG << als_obj->als_to_mls.so3().matrix() << "\n";            //"Rotation (SO3):\n"
                    foutG.close();
                    als2mls_saved = true;

                }
            }
            else
            {
                continue; // wait till we integrate ALS
            }
#endif

            const V3D &t_model = state_point.pos;
            Eigen::Quaterniond q_model(state_point.rot.matrix());
            q_model.normalize();

            std::ofstream foutMLS(poseSavePath + "MLS.txt", std::ios::app);
            foutMLS.setf(std::ios::fixed, std::ios::floatfield);
            foutMLS.precision(20);
            // # ' id time tx ty tz qx qy qz qw' - tum format(scan id, scan timestamp seconds, translation and rotation quaternion)
            foutMLS << scan_id << " " << std::to_string(lidar_end_time) << " " << t_model(0) << " " << t_model(1) << " " << t_model(2) << " "
                    << q_model.x() << " " << q_model.y() << " " << q_model.z() << " " << q_model.w() << std::endl;
            foutMLS.close();
            //--------------------------------------------------------
            

            if (save_clouds && false) //&& false this can save the cloud directly using the IMU motion compensation
            {
                switch (lidar_type)
                {
                case Hesai:
                    std::cout << "Hesai save the cloud" << std::endl;
                    {
                        // const pcl::PointCloud<hesai_ros::Point> &pl_orig = imu_obj->DeSkewAndSave_IMU<hesai_ros::Point>(Measures.lidar_msg, state_point);
                        // std::cout << "save " << pl_orig.size() << " points" << std::endl;

                        // std::string filename = poseSavePath + "Hesai/" + std::to_string(scan_id) + "_cloud_" + std::to_string(lidar_end_time) + ".pcd";
                        // pcl::io::savePCDFile(filename, pl_orig, true); // Binary format

                        // PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
                        // msg2cloud(Measures.lidar_msg, ptr);

                        // std::string filename = poseSavePath + "Hesai/" + std::to_string(scan_id) + "_cloud_" + std::to_string(lidar_end_time) + ".pcd";
                        // pcl::io::savePCDFile(filename, *ptr, true); // Binary format

                        // if(true)
                        // {
                        //     //save the motion compensated scan in sensor-body frame
                        //     std::string filename = poseSavePath + "Hesai_body/" + std::to_string(scan_id) + "_cloud_" + std::to_string(lidar_end_time) + ".pcd";
                        //     pcl::io::savePCDFile(filename, *feats_undistort, true); // Binary format
                        // }
                    }
                    break;

                default:
                    std::cout << "Unknown LIDAR type:" << lidar_type << std::endl;
                    break;
                }
            }
        }
    }

    std::cout << "End of the bag file" << std::endl;
    for (auto &b : bags)
        b->close();
}


