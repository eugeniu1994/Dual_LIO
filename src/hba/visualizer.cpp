#include "hba/visualizer.hpp"

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <tsl/robin_map.h>

#include <array>
#include <unordered_map>

namespace hba
{
    namespace
    {
        using CloudI = pcl::PointCloud<pcl::PointXYZI>;

        struct KeyHash
        {
            std::size_t operator()(const Eigen::Vector3i &v) const noexcept
            {
                return (static_cast<std::size_t>(v.x()) * 73856093u) ^ (static_cast<std::size_t>(v.y()) * 19349669u) ^
                       (static_cast<std::size_t>(v.z()) * 83492791u);
            }
        };

        pcl::PointXYZI makePoint(const V3D &p, float intensity)
        {
            pcl::PointXYZI q;
            q.x = static_cast<float>(p.x());
            q.y = static_cast<float>(p.y());
            q.z = static_cast<float>(p.z());
            q.intensity = intensity;
            return q;
        }


        template <typename Out>
        void forEachWorldPoint(const Node &node, Out out)
        {
            pcl::PointCloud<pcl::PointXYZ> cloud;
            if (pcl::io::loadPCDFile(node.cloud_path, cloud) != 0)
                return;
            const Eigen::Matrix3d R = node.pose.rotation().matrix();
            const V3D t = node.pose.translation();
            for (const auto &p : cloud.points)
                out(R * V3D(p.x, p.y, p.z) + t);
        }

        std_msgs::ColorRGBA levelColor(std::size_t level, float alpha)
        {
            static const std::array<std::array<float, 3>, 6> colors{{{0.1f, 0.6f, 1.0f},
                                                                     {0.1f, 0.9f, 0.3f},
                                                                     {1.0f, 0.75f, 0.1f},
                                                                     {1.0f, 0.25f, 0.15f},
                                                                     {0.75f, 0.2f, 1.0f},
                                                                     {0.1f, 0.9f, 0.9f}}};
            const auto &c = colors[level % colors.size()];
            std_msgs::ColorRGBA color;
            color.r = c[0];
            color.g = c[1];
            color.b = c[2];
            color.a = alpha;
            return color;
        }

        geometry_msgs::Point toPoint(const V3D &p)
        {
            geometry_msgs::Point q;
            q.x = p.x();
            q.y = p.y();
            q.z = p.z();
            return q;
        }

        nav_msgs::Path toPath(const std::vector<Node> &scans, const std::string &frame)
        {
            nav_msgs::Path path;
            path.header.frame_id = frame;
            path.header.stamp = ros::Time::now();
            path.poses.reserve(scans.size());
            for (const Node &n : scans)
            {
                geometry_msgs::PoseStamped ps;
                ps.header = path.header;
                ps.pose.position = toPoint(n.pose.translation());
                const auto q = n.pose.rotation().toQuaternion();
                ps.pose.orientation.x = q.x();
                ps.pose.orientation.y = q.y();
                ps.pose.orientation.z = q.z();
                ps.pose.orientation.w = q.w();
                path.poses.push_back(ps);
            }
            return path;
        }

        void publishCloud(const ros::Publisher &pub, CloudI &cloud, const std::string &frame)
        {
            cloud.width = static_cast<std::uint32_t>(cloud.size());
            cloud.height = 1;
            cloud.is_dense = true;
            sensor_msgs::PointCloud2 msg;
            pcl::toROSMsg(cloud, msg);
            msg.header.frame_id = frame;
            msg.header.stamp = ros::Time::now();
            pub.publish(msg);
        }
    } // namespace

    Visualizer::Visualizer(ros::NodeHandle &nh, bool enabled, std::string frame_id)
        : enabled_(enabled), frame_(std::move(frame_id))
    {
        if (!enabled_)
            return;
        // Latched, so RViz gets the last message even if it is started later.
        initial_path_ = nh.advertise<nav_msgs::Path>("/MLS/trajectory", 1, true);
        path_ = nh.advertise<nav_msgs::Path>("/hba/trajectory", 1, true);
        corrections_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_debug", 1, true);
        hierarchy_ = nh.advertise<visualization_msgs::MarkerArray>("/pose_graph_markers", 1, true);
        submaps_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 1, true);
        map_ = nh.advertise<sensor_msgs::PointCloud2>("/Laser_map", 1, true);
        voxel_points_ = nh.advertise<sensor_msgs::PointCloud2>("/ba_voxel_map", 1, true);
        voxel_normals_ = nh.advertise<visualization_msgs::Marker>("/ba_voxel_map_normals", 1, true);

        ros::Duration(1.0).sleep(); // give subscribers time to connect (they decide what is computed)
        ros::spinOnce();
    }

    void Visualizer::initialTrajectory(const std::vector<Node> &scans)
    {
        if (enabled_)
            initial_path_.publish(toPath(scans, frame_));
    }

    void Visualizer::trajectory(const std::vector<Node> &scans)
    {
        if (enabled_)
            path_.publish(toPath(scans, frame_));
    }

    void Visualizer::corrections(const std::vector<gtsam::Pose3> &initial, const std::vector<Node> &scans)
    {
        if (!enabled_)
            return;
        CloudI cloud;
        for (std::size_t i = 0; i < scans.size() && i < initial.size(); ++i)
        {
            const double correction = gtsam::Pose3::Logmap(initial[i].between(scans[i].pose)).norm();
            cloud.push_back(makePoint(scans[i].pose.translation(), static_cast<float>(correction)));
        }
        publishCloud(corrections_, cloud, frame_);
    }

    void Visualizer::hierarchy(const Hierarchy &h, double level_z_offset)
    {
        if (!enabled_)
            return;

        std::unordered_map<std::size_t, const Node *> by_id;
        const auto position = [&](const Node &n)
        {
            V3D p = n.pose.translation();
            p.z() += level_z_offset * n.level;
            return toPoint(p);
        };

        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker clear;
        clear.action = visualization_msgs::Marker::DELETEALL;
        markers.markers.push_back(clear);

        for (std::size_t level = 0; level < h.levels.size(); ++level)
        {
            visualization_msgs::Marker m;
            m.header.frame_id = frame_;
            m.header.stamp = ros::Time::now();
            m.ns = "hba_nodes";
            m.id = static_cast<int>(level);
            m.type = visualization_msgs::Marker::SPHERE_LIST;
            m.pose.orientation.w = 1.0;
            m.scale.x = m.scale.y = m.scale.z = 0.25 + 0.12 * level;
            m.color = levelColor(level, 0.7f);
            for (const Node &n : h.levels[level])
            {
                by_id[n.id] = &n;
                m.points.push_back(position(n));
            }
            markers.markers.push_back(m);
        }

        visualization_msgs::Marker tree, loops;
        tree.header.frame_id = loops.header.frame_id = frame_;
        tree.header.stamp = loops.header.stamp = ros::Time::now();
        tree.type = loops.type = visualization_msgs::Marker::LINE_LIST;
        tree.pose.orientation.w = loops.pose.orientation.w = 1.0;
        tree.ns = "hba_edges";
        loops.ns = "hba_loop_edges";
        tree.scale.x = 0.035;
        loops.scale.x = 0.075;
        loops.color.r = 1.0f;
        loops.color.g = 0.05f;
        loops.color.b = 0.85f;
        loops.color.a = 0.95f;

        for (const Edge &e : h.edges)
        {
            const auto parent = by_id.find(e.parent);
            const auto child = by_id.find(e.child);
            if (parent == by_id.end() || child == by_id.end())
                continue;
            visualization_msgs::Marker &m = e.loop ? loops : tree;
            m.points.push_back(position(*parent->second));
            m.points.push_back(position(*child->second));
            if (!e.loop)
            {
                const auto c = levelColor(parent->second->level, 0.4f);
                m.colors.push_back(c);
                m.colors.push_back(c);
            }
        }
        markers.markers.push_back(tree);
        if (!loops.points.empty())
            markers.markers.push_back(loops);
        hierarchy_.publish(markers);
    }

    void Visualizer::submaps(const std::vector<Node> &nodes)
    {
        if (!active(submaps_))
            return;
        CloudI cloud;
        for (std::size_t i = 0; i < nodes.size(); ++i)
            forEachWorldPoint(nodes[i], [&](const V3D &p)
                              { cloud.push_back(makePoint(p, static_cast<float>(i))); });
        publishCloud(submaps_, cloud, frame_);
    }

    void Visualizer::map(const std::vector<Node> &scans, double leaf)
    {
        if (!active(map_))
            return;
        tsl::robin_map<Eigen::Vector3i, pcl::PointXYZI, KeyHash> grid; // first point per leaf
        for (std::size_t i = 0; i < scans.size(); ++i)
            forEachWorldPoint(scans[i], [&](const V3D &p)
                              { grid.try_emplace((p / leaf).array().floor().cast<int>(),
                                                 makePoint(p, static_cast<float>(i))); });
        CloudI cloud;
        cloud.reserve(grid.size());
        for (const auto &[key, p] : grid)
            cloud.push_back(p);
        publishCloud(map_, cloud, frame_);
    }

    bool Visualizer::wantsVoxels() const { return active(voxel_points_) || active(voxel_normals_); }

    void Visualizer::voxels(const VoxelDebug &debug)
    {
        if (!enabled_)
            return;
        if (active(voxel_points_))
        {
            CloudI cloud;
            for (std::size_t i = 0; i < debug.points.size(); ++i)
                cloud.push_back(makePoint(debug.points[i], static_cast<float>((debug.voxel_index[i] * 7919) % 1000)));
            publishCloud(voxel_points_, cloud, frame_);
        }
        if (active(voxel_normals_))
        {
            visualization_msgs::Marker m;
            m.header.frame_id = frame_;
            m.header.stamp = ros::Time::now();
            m.ns = "voxel_normals";
            m.type = visualization_msgs::Marker::LINE_LIST;
            m.pose.orientation.w = 1.0;
            m.scale.x = 0.05;
            m.color.g = 1.0f;
            m.color.a = 1.0f;
            for (const auto &plane : debug.planes)
            {
                m.points.push_back(toPoint(plane.centroid));
                m.points.push_back(toPoint(plane.centroid + 0.5 * plane.normal));
            }
            voxel_normals_.publish(m);
        }
    }

} // namespace hba
