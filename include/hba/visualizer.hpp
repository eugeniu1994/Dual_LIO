#pragma once


#include "hba/hba.hpp"

#include <ros/ros.h>

namespace hba
{
    class Visualizer
    {
    public:
        Visualizer(ros::NodeHandle &nh, bool enabled, std::string frame_id = "world");

        void initialTrajectory(const std::vector<Node> &scans);
        void trajectory(const std::vector<Node> &scans);
        void corrections(const std::vector<gtsam::Pose3> &initial, const std::vector<Node> &scans);
        void hierarchy(const Hierarchy &hierarchy, double level_z_offset = 2.0);
        void submaps(const std::vector<Node> &nodes);
        void map(const std::vector<Node> &scans, double leaf);
        void voxels(const VoxelDebug &debug);

        bool wantsVoxels() const;

    private:
        bool active(const ros::Publisher &pub) const { return enabled_ && pub.getNumSubscribers() > 0; }

        bool enabled_;
        std::string frame_;
        ros::Publisher initial_path_, path_, corrections_, hierarchy_, submaps_, map_, voxel_points_, voxel_normals_;
    };

} // namespace hba
