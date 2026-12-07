
#ifndef USE_ESTIMATOR_H1
#define USE_ESTIMATOR_H1

#pragma once

#include <cstdlib>
#include <boost/bind.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <utils.h>


#include "VoxelHashMap.hpp"


#include "cloudProcessing.hpp"

// #define try_octree
#ifdef try_octree
#include "voxel_map_util.hpp"
#endif

// 24-dimensional state x
struct state
{
    V3D pos = Zero3d;
    Sophus::SO3 rot = Sophus::SO3(M3D::Identity());
    Sophus::SO3 offset_R_L_I = Sophus::SO3(M3D::Identity());
    V3D offset_T_L_I = Zero3d;
    V3D vel = Zero3d;
    V3D bg = Zero3d;
    V3D ba = Zero3d;
    V3D grav = Eigen::Vector3d(0, 0, -G_m_s2);
};

// Input u
struct input
{
    V3D acc = Zero3d;
    V3D gyro = Zero3d;
};

Eigen::Matrix<double, noise_size, noise_size> process_noise_cov();
Eigen::Matrix<double, state_size, 1> f(state s, input in);
Eigen::Matrix<double, state_size, state_size> df_dx(state s, input in);
Eigen::Matrix<double, state_size, noise_size> df_dw(state s, input in);

using namespace ekf;

struct obj_struct
{
    bool valid;
    bool converge;
};

class Estimator
{
public:
    Estimator() {};
    ~Estimator() {};

    state get_x();
    cov get_P();
    cov get_Fx();

    void set_x(state &input_state);
    void set_P(cov &input_cov);

    void predict(double &dt, Eigen::Matrix<double, noise_size, noise_size> &Q, const input &i_in);

    state boxplus(state x, vectorized_state f_);
    vectorized_state boxminus(state x1, state x2);

    inline void print_state(const state &x)
    {
        std::cout << "\n State:" << std::endl;
        std::cout << "Pos:" << x.pos.transpose() << std::endl;
        std::cout << "Rot:" << x.rot.matrix() << std::endl;
        std::cout << "offset_R_L_I:" << x.offset_R_L_I.matrix() << std::endl;
        std::cout << "offset_T_L_I:" << x.offset_T_L_I.transpose() << std::endl;
        std::cout << "vel:" << x.vel.transpose() << std::endl;
        std::cout << "bg:" << x.bg.transpose() << std::endl;
        std::cout << "ba:" << x.ba.transpose() << std::endl;
        std::cout << "grav:" << x.grav.transpose() << std::endl;
    }

    inline void print_dx(const vectorized_state &x)
    {
        std::cout << "\n DX State:" << std::endl;
        std::cout << "Pos:" << x.block<3, 1>(P_ID, 0).transpose() << std::endl;
        std::cout << "Rot:" << x.block<3, 1>(R_ID, 0).transpose() << std::endl;
        std::cout << "offset_R_L_I:" << x.block<3, 1>(Re_ID, 0).transpose() << std::endl;
        std::cout << "offset_T_L_I:" << x.block<3, 1>(Te_ID, 0).transpose() << std::endl;
        std::cout << "vel:" << x.block<3, 1>(V_ID, 0).transpose() << std::endl;
        std::cout << "bg:" << x.block<3, 1>(BG_ID, 0).transpose() << std::endl;
        std::cout << "ba:" << x.block<3, 1>(BA_ID, 0).transpose() << std::endl;
        std::cout << "grav:" << x.block<3, 1>(G_ID, 0).transpose() << std::endl;
    }

protected:
    state x_;
    cov P_ = cov::Identity(); // 24X24
    cov Fx = cov::Identity(); // 24X24
};

struct PointWithCovariance
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Vector3d point_sensor;
    Eigen::Matrix3d covariance_sensor;

    Eigen::Vector3d point_world;
    Eigen::Matrix3d covariance_world;
};

using PointCovVector =
    std::vector<PointWithCovariance,
                Eigen::aligned_allocator<PointWithCovariance>>;



class MAP_ : public Estimator
{
public:
    cov edge_cov;

    MAP_() {};
    ~MAP_() {};

    void setLocalPoints(PointCloudXYZI::Ptr &src_cloud, int scan_id);

    void update_SE3(int maximum_iter, const Sophus::SE3 &measured_se3, const V3D &se3_std_pos_m, const V3D &se3_std_rot_deg);
    void PublishPlaneNormals(ros::Publisher &mls_pub, ros::Publisher &mls_dual_pub, ros::Publisher &als_pub, ros::Publisher &lc_pub, const double time_sec, const int N, const double normal_length = 1.0);

    int update(PointCloudXYZI::Ptr &full_cloud, int maximum_iter, bool extrinsic_est, PointCloudXYZI::Ptr &src_cloud, VoxelHashMap &searchGrid, TreeDetector *treeDetector = nullptr,
               const bool use_als = false, const PointCloudXYZI::Ptr &als_map = nullptr, const pcl::KdTreeFLANN<PointType>::Ptr &als_tree = nullptr,                           // prior ALS map
               const bool use_se3 = false, const Sophus::SE3 &gnss_se3 = Sophus::SE3(), const V3D &se3_std_pos_m = V3D::Zero(), const V3D &se3_std_rot_deg = V3D::Zero(),      // absolute SE3 meas,
               bool use_se3_rel = false, const Sophus::SE3 &se3_rel = Sophus::SE3(), const V3D &se3_rel_std_pos_m = V3D::Zero(), const V3D &se3_rel_std_rot_deg = V3D::Zero(), // relative SE3 meas,
               const Sophus::SE3 &prev_X = Sophus::SE3(),
               const bool use_lc = false,
               const PointCloudXYZI::Ptr &lc_map = nullptr,
               const pcl::KdTreeFLANN<PointType>::Ptr &lc_tree = nullptr);

#ifdef BUILD_WITH_TREES
    std::tuple<cov, vectorized_state, int, double, cov> BuildTreeCylinderSystem_openMP(
        const state &x, const std::vector<LandmarkCorrespondence> &da, const Sophus::SE3 &lidar_to_imu);
#endif

    int test_lm(int maximum_iter, bool extrinsic_est, PointCloudXYZI::Ptr &feats_down_body,
                VoxelHashMap &searchGrid);

    void check_body_cov(PointCloudXYZI::Ptr &feats_down_body, ros::Publisher &cloud_pub, ros::Publisher &covariance_pub);
    
    #ifdef try_octree
    int test_this(int maximum_iter, 
        bool extrinsic_est, PointCloudXYZI::Ptr &src_cloud, std::unordered_map<VOXEL_LOC, OctoTree *> &searchGrid, const std::vector<M3D> &var_down_body);
    #endif
};


//---------------------------------------
#ifdef try_octree
inline void transformLidar(const state &state_point, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud)
{
    trans_cloud->clear();
    for (size_t i = 0; i < input_cloud->size(); i++)
    {
        PointType p_c = input_cloud->points[i];
        Eigen::Vector3d p_lidar(p_c.x, p_c.y, p_c.z);
        // HACK we need to specify p_body as a V3D type!!!
        V3D p_body = state_point.rot * (state_point.offset_R_L_I * p_lidar + state_point.offset_T_L_I) + state_point.pos;
        PointType pi;
        pi.x = p_body(0);
        pi.y = p_body(1);
        pi.z = p_body(2);
        pi.intensity = p_c.intensity;
        trans_cloud->points.push_back(pi);
    }
}

inline M3D transformLiDARCovToWorld(V3D &p_lidar, state &s, MAP_ &kf, const M3D &COV_lidar)
{
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(p_lidar);
    // auto s = kf.get_x();

    // Variance propagation from lidar to body
    // Note that the var of the extrinsic parameter is rot first, then pos.
    M3D il_rot_var = kf.get_P().block<3, 3>(Re_ID, Re_ID);
    M3D il_t_var = kf.get_P().block<3, 3>(Te_ID, Te_ID);

    M3D COV_body =
        s.offset_R_L_I.matrix() * COV_lidar * s.offset_R_L_I.matrix().transpose() + s.offset_R_L_I.matrix() * (-point_crossmat) * il_rot_var * (-point_crossmat).transpose() * s.offset_R_L_I.matrix().transpose() + il_t_var;

    V3D p_body = s.offset_R_L_I * p_lidar + s.offset_T_L_I;

    point_crossmat << SKEW_SYM_MATRX(p_body);
    M3D rot_var = kf.get_P().block<3, 3>(R_ID, R_ID);
    M3D t_var = kf.get_P().block<3, 3>(P_ID, P_ID);

    M3D COV_world =
        s.rot.matrix() * COV_body * s.rot.matrix().transpose() + s.rot.matrix() * (-point_crossmat) * rot_var * (-point_crossmat).transpose() * s.rot.matrix().transpose() + t_var;

    return COV_world;
}
#endif


#endif
