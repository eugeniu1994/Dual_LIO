
#include "hba/hba.hpp"
#include "hba/visualizer.hpp"
#include "utils.h"

#include <ros/ros.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>

namespace fs = std::filesystem;

namespace
{
    template <typename T>
    void param(const ros::NodeHandle &nh, const std::string &name, T &value)
    {
        nh.param<T>("hba/" + name, value, value);
    }

    hba::Config loadConfig(const ros::NodeHandle &nh)
    {
        hba::Config c;
        std::string mode = "cluster";
        param(nh, "mode", mode);
        if (mode == "cluster")
            c.mode = hba::VoxelMode::Cluster;
        else if (mode == "first_point")
            c.mode = hba::VoxelMode::FirstPoint;
        else
            throw std::invalid_argument("hba/mode must be 'cluster' or 'first_point', got '" + mode + "'");

        param(nh, "min_range", c.min_range);
        param(nh, "max_range", c.max_range);
        param(nh, "cluster/scan_leaf", c.scan_leaf);
        param(nh, "cluster/max_points_per_voxel_node", c.max_points_per_voxel_node);
        param(nh, "cluster/min_points_per_voxel", c.min_points_per_voxel);
        param(nh, "first_point/leaf", c.first_point_leaf);
        param(nh, "first_point/min_points_per_voxel", c.first_point_min_points);
        param(nh, "ba_voxel", c.ba_voxel);
        param(nh, "submap_leaf", c.submap_leaf);
        param(nh, "voxel_scale", c.voxel_scale);
        param(nh, "min_nodes_per_voxel", c.min_nodes_per_voxel);
        param(nh, "max_nodes_per_voxel", c.max_nodes_per_voxel);

        c.max_planarity = planarity_threshold; //0.04

        std::string factor = "p2plane";
        param(nh, "factor", factor);
        if (factor == "eigen")
            c.factor_model = hba::VoxelPlaneFactor::Model::Eigen;
        else if (factor == "p2plane")
            c.factor_model = hba::VoxelPlaneFactor::Model::PointToPlane;
        else
            throw std::invalid_argument("hba/factor must be 'eigen' or 'p2plane', got '" + factor + "'");

        c.plane_sigma = 0.03;// this is not used,  only for balm test

        c.point_var = LASER_POINT_COV;

        param(nh, "p2plane_fixed_plane", c.p2plane_fixed_plane);

        c.huber_k = 1;

        param(nh, "ba_iterations", c.ba_iterations);
        param(nh, "use_levenberg", c.use_levenberg);
        param(nh, "odom_sigma_rot", c.odom_sigma_rot);
        param(nh, "odom_sigma_trans", c.odom_sigma_trans);

        param(nh, "num_levels", c.num_levels);
        param(nh, "window", c.window);
        param(nh, "stride", c.stride);
        param(nh, "stop_size", c.stop_size);
        param(nh, "num_threads", c.num_threads);
        param(nh, "top_pairwise", c.top_pairwise);

        param(nh, "loop_closures", c.loop_closures);
        param(nh, "loop_max_level", c.loop_max_level);
        param(nh, "loop_radius", c.loop_radius);
        param(nh, "max_loop_windows", c.max_loop_windows);

        param(nh, "edge_sigma_rot", c.edge_sigma_rot);
        param(nh, "edge_sigma_trans", c.edge_sigma_trans);
        param(nh, "pgo_iterations", c.pgo_iterations);
        param(nh, "verbose", c.verbose);
        return c;
    }

    fs::path resolve(const fs::path &base, const std::string &p) { return fs::path(p).is_absolute() ? fs::path(p) : base / p; }

    gtsam::Pose3 loadLidarToImu(const ros::NodeHandle &nh)
    {
        std::vector<double> t, R;
        nh.param("common/extrinsic_T", t, std::vector<double>());
        nh.param("common/extrinsic_R", R, std::vector<double>());
        if (t.size() != 3 || R.size() != 9)
        {
            ROS_WARN("common/extrinsic_T/R not set: using identity LiDAR->IMU extrinsic");
            return gtsam::Pose3();
        }
        Eigen::Matrix3d rot;
        rot << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8]; 
        return gtsam::Pose3(gtsam::Rot3(rot), gtsam::Point3(t[0], t[1], t[2]));
    }

    //dict of the scans and ids  
    std::map<std::int64_t, std::string> indexScans(const fs::path &dir)
    {
        std::map<std::int64_t, std::string> scans;
        for (const auto &entry : fs::directory_iterator(dir))
        {
            const std::string name = entry.path().filename().string();
            const std::size_t marker = name.find("_cloud_");
            if (!entry.is_regular_file() || entry.path().extension() != ".pcd" || marker == std::string::npos)
                continue;
            try
            {
                scans.emplace(std::stoll(name.substr(0, marker)), entry.path().string());
            }
            catch (const std::exception &)
            {
                //maybe I should add an error message or something here
            }
        }
        return scans;
    }

    // get the traj 
    std::vector<hba::Scan> readScans(const fs::path &file, const std::map<std::int64_t, std::string> &clouds,const gtsam::Pose3 &T_I_L)
    {
        std::ifstream in(file);
        if (!in)
            throw std::runtime_error("Cannot open trajectory " + file.string());

        std::vector<hba::Scan> scans;
        std::size_t missing = 0;
        hba::Scan s;
        double tx, ty, tz, qx, qy, qz, qw;
        while (in >> s.id >> s.time >> tx >> ty >> tz >> qx >> qy >> qz >> qw)
        {
            const auto cloud = clouds.find(s.id);
            if (cloud == clouds.end())
            {
                ++missing;
                continue;
            }
            const Eigen::Quaterniond q = Eigen::Quaterniond(qw, qx, qy, qz).normalized();
            s.pose = gtsam::Pose3(gtsam::Rot3(q), gtsam::Point3(tx, ty, tz)) * T_I_L;
            s.cloud_path = cloud->second;
            scans.push_back(s);
        }
        if (missing)
            ROS_WARN_STREAM(missing << " trajectory entries have no cloud and were skipped");
        return scans;
    }

    void saveTrajectory(const fs::path &file, const std::vector<hba::Scan> &scans, const std::vector<hba::Node> &nodes,const gtsam::Pose3 &T_I_L)
    {
        std::ofstream out(file, std::ios::trunc);
        out << std::fixed;
        const gtsam::Pose3 T_L_I = T_I_L.inverse();
        for (std::size_t i = 0; i < scans.size(); ++i)
        {
            const gtsam::Pose3 T = nodes[i].pose * T_L_I; 
            const auto q = T.rotation().toQuaternion();
            out << scans[i].id << " " << std::setprecision(6) << scans[i].time << " " << std::setprecision(9)
                << T.x() << " " << T.y() << " " << T.z() << " " << q.x() << " " << q.y() << " " << q.z() << " "
                << q.w() << "\n";
        }
    }

    // robust to noise, add noise to each pose 
    void addTestNoise(std::vector<hba::Scan> &scans, int level)
    {
        static const double trans[] = {0.01, 0.02, 0.05, 0.10, 0.15, 0.20, 0.25};  // met
        static const double rot_deg[] = {0.1, 0.2, 0.5, 1.0, 2.0, 3.0, 4.0};    // deg
        if (level < 0 || level > 6)
            return;
        std::mt19937 gen(42);
        std::normal_distribution<double> normal(0.0, 1.0);
        for (std::size_t i = 1; i < scans.size(); ++i)
        {
            const V3D dt(normal(gen), normal(gen), normal(gen));
            const V3D dr(normal(gen), normal(gen), normal(gen));
            gtsam::Vector6 xi;
            xi << rot_deg[level] * M_PI / 180.0 * dr.normalized(), trans[level] * dt.normalized();
            scans[i].pose = scans[i].pose * gtsam::Pose3::Expmap(xi);
        }
        ROS_WARN("Test noise level %d added: %.2f m, %.1f deg per pose", level, trans[level], rot_deg[level]);
    }

} // namespace

int main(int argc, char **argv)
{
    ros::init(argc, argv, "hba_smoother");
    ros::NodeHandle nh;

    try
    {
        std::string data_dir, trajectory = "MLS.txt", scan_dir = "Hesai_body", work_dir = "hba_work",output_name = "BA_MLS.txt";
        bool use_hierarchy = true, visualize = true;
        int outer_iterations = 20, coarse_iterations = 5, test_noise_level = -1, show_submap_level = 1;
        double converge_trans = 0.005, converge_rot_deg = 0.02, map_leaf = 0.2, coarse_voxel_scale = 2.0;

        nh.param<std::string>("publish/poseSavePath", data_dir, "");
        param(nh, "trajectory", trajectory);
        param(nh, "scan_dir", scan_dir);

        param(nh, "work_dir", work_dir);
        param(nh, "output_name", output_name);
        param(nh, "use_hierarchy", use_hierarchy);
        param(nh, "outer_iterations", outer_iterations);
        param(nh, "coarse_iterations", coarse_iterations);
        param(nh, "coarse_voxel_scale", coarse_voxel_scale);
        param(nh, "converge_trans", converge_trans);
        param(nh, "converge_rot_deg", converge_rot_deg);
        param(nh, "test_noise_level", test_noise_level);
        param(nh, "visualize", visualize);
        param(nh, "show_submap_level", show_submap_level);
        param(nh, "map_leaf", map_leaf);

        if (data_dir.empty())
            throw std::runtime_error("Set hba/data_dir (or publish/poseSavePath)");
        const fs::path out_dir = fs::path(data_dir);
        fs::create_directories(out_dir);

        hba::Config config = loadConfig(nh);
        config.work_dir = resolve(out_dir, work_dir).string();
        config.validate();

        const gtsam::Pose3 T_I_L = loadLidarToImu(nh);
        hba::Visualizer vis(nh, visualize);

        // load the clouds dict and scans and poses
        const auto clouds = indexScans(resolve(data_dir, scan_dir));
        std::vector<hba::Scan> scans = readScans(resolve(data_dir, trajectory), clouds, T_I_L);
        ROS_INFO_STREAM("Loaded " << scans.size() << " scans with poses (" << clouds.size() << " clouds on disk)");
        if (scans.size() < 2)
            throw std::runtime_error("Need at least two scans");
        addTestNoise(scans, test_noise_level); //this will not do anything, if the test noise is out of 1-6



        //STart the BA smoothing part
        std::vector<hba::Node> nodes = hba::prepareScans(scans, config);
        std::vector<gtsam::Pose3> initial;
        for (const auto &n : nodes)
            initial.push_back(n.pose);

        vis.initialTrajectory(nodes);
        vis.corrections(initial, nodes);
        vis.map(nodes, map_leaf);

        // find the data associs.. for voxels
        std::ofstream stats(out_dir / "smooth_stat.txt", std::ios::trunc);
        double total_time = 0.0;
        for (int it = 0; it < outer_iterations && ros::ok(); ++it)
        {
            // Coarse to fine
            const bool coarse = it < coarse_iterations;
            config.voxel_multiplier = coarse ? coarse_voxel_scale : 1.0;
            std::cout << "\n---- Smoothing iter " << it + 1 << "/" << outer_iterations
                      << (coarse ? " (coarse, voxel x" + std::to_string(coarse_voxel_scale) + ")" : "") << " ------------------\n";
            const auto start = std::chrono::steady_clock::now();
            const std::vector<hba::Node> before = nodes;

            if (use_hierarchy)
            {
                const hba::Hierarchy h = hba::runHierarchicalPass(nodes, config);
                vis.hierarchy(h);
                const std::size_t level = std::min<std::size_t>(std::max(0, show_submap_level), h.levels.size() - 1);
                vis.submaps(h.levels[level]);
            }
            else
            {
                hba::VoxelDebug debug;
                hba::runFullPass(nodes, config, vis.wantsVoxels() ? &debug : nullptr);
                vis.voxels(debug);
            }

            //check the delta coorrection,
            double max_trans = 0.0, max_rot = 0.0, rms_trans = 0.0, rms_rot = 0.0;
            for (std::size_t i = 0; i < nodes.size(); ++i)
            {
                const gtsam::Pose3 d = before[i].pose.between(nodes[i].pose);
                const double dt = d.translation().norm();
                const double dr = gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI;
                max_trans = std::max(max_trans, dt);
                max_rot = std::max(max_rot, dr);
                rms_trans += dt * dt;
                rms_rot += dr * dr;
            }
            rms_trans = std::sqrt(rms_trans / nodes.size());
            rms_rot = std::sqrt(rms_rot / nodes.size());
            const double time = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            total_time += time;

            saveTrajectory(out_dir / ("BA_MLS_" + std::to_string(it) + ".txt"), scans, nodes, T_I_L);
            stats << it << " " << time << " " << rms_trans << " " << rms_rot << " " << max_trans << " " << max_rot<< std::endl;
            std::cout << "Iter " << it + 1 << ": " << time << " s, corr. rms " << rms_trans << " m / " << rms_rot
                      << " deg, max " << max_trans << " m / " << max_rot << " deg\n";

            vis.trajectory(nodes);
            vis.corrections(initial, nodes);
            vis.map(nodes, map_leaf);
            ros::spinOnce();

            if (!coarse && rms_trans < converge_trans && rms_rot < converge_rot_deg)
            {
                std::cout << "Done  .\n";
                break;
            }
        }

        saveTrajectory(out_dir / output_name, scans, nodes, T_I_L);
        std::cout << "Done in " << total_time << " s. Result: " << (out_dir / output_name).string() << std::endl;
    }
    catch (const std::exception &e)
    {
        ROS_ERROR_STREAM("Smoothing, something is wrong- >>> " << e.what());
        return 1;
    }

    ros::spin();
    return 0;
}
