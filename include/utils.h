#ifndef COMMON_LIB_H1
#define COMMON_LIB_H1

#pragma once
#define PCL_NO_PRECOMPILE

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/NavSatFix.h>
#include <gps_common/GPSFix.h>

#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>

#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include <eigen_conversions/eigen_msg.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/crop_box.h>

#include <ctime>
#include <fstream>
#include <iostream>
#include <chrono>
#include <queue>

#include <Pose6D.h>
#include <point_definitions.hpp>

#include <sophus/se3.h>
#include <sophus/so3.h>

#include <thread>
#ifdef _OPENMP
#include <omp.h>
#endif

#define debug_normals

#define DEBUG_CODE

#define LASER_POINT_COV (0.001)

#define NUM_MATCH_POINTS (5)





extern bool use_trees;
extern double planarity_threshold;

// inline int NUM_THREADS = 16;
constexpr int NUM_THREADS = 8; // 1

constexpr double ESTIMATION_THRESHOLD_ = 0.001;
const double G_m_s2 = 9.81; // positive z axis up
// const double G_m_s2 = -9.81; // test
constexpr double robust_sigma = 1.0; // 1-sigma,

const float rad2deg = 180.0f / M_PI;


extern bool world_orientation;

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]
#define SKEW_SYM_MATRX(v) 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0

typedef s_mls::Pose6D Pose6D;

typedef Eigen::Vector3d V3D;
typedef Eigen::Matrix3d M3D;
typedef Eigen::Matrix<double, 6, 6> Matrix6d;
typedef Eigen::Matrix<double, 6, 1> Vector6d;
extern M3D Eye3d;
extern V3D Zero3d;

typedef std::vector<PointType, Eigen::aligned_allocator<PointType>> PointVector;
// pos, rot, extrinsic_R, extrinsic_t, vel, bg, ba, grav
enum StateID
{
    P_ID = 0,
    R_ID = 3,
    Re_ID = 6,
    Te_ID = 9,
    V_ID = 12,
    BG_ID = 15,
    BA_ID = 18,
    G_ID = 21
};
// gyroscope variance, acceleration variance, bias gyro var, bias acc var
enum NoiseID
{
    G_VAR_ID = 0,
    A_VAR_ID = 3,
    BG_VAR_ID = 6,
    BA_VAR_ID = 9
};

constexpr int state_size = 24;
constexpr int noise_size = 12;
typedef Eigen::Matrix<double, state_size, state_size> cov;     // 24X24 covariance matrix
typedef Eigen::Matrix<double, state_size, 1> vectorized_state; // 24X1 vector
using Jacobian_plane = Eigen::Matrix<double, 1, state_size>;
using Jacobian_point = Eigen::Matrix<double, 3, state_size>;
using Vector4d = Eigen::Matrix<double, 4, 1>;

#define Matrix3_6 Eigen::Matrix<double, 3, 6>

inline double tolerance() { return 1e-5; }
inline M3D hat(const V3D &v)
{
    M3D m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

// right jacobian
inline M3D J_right(const V3D &v)
{
    M3D I = M3D::Identity();
    const double squaredNorm = v.squaredNorm();
    const double norm = std::sqrt(squaredNorm);

    if (norm < tolerance())
    {
        return I;
    }

    const M3D v_hat = hat(v);

    return (I - (1.0 - std::cos(norm)) / squaredNorm * v_hat + (1.0 - std::sin(norm) / norm) / squaredNorm * (v_hat * v_hat));
}

inline M3D Jr_inv(const Eigen::Vector3d &phi)
{
    double theta = phi.norm();
    M3D I = M3D::Identity();

    if (theta < tolerance())
    {
        M3D phi_hat = hat(phi);
        return I + 0.5 * phi_hat + (1.0 / 12.0) * phi_hat * phi_hat;
    }
    else
    {
        M3D phi_hat = hat(phi);
        M3D phi_hat2 = phi_hat * phi_hat;

        double a = 1.0 / (theta * theta);
        double b = (1 + cos(theta)) / (2 * theta * sin(theta));

        return I + 0.5 * phi_hat + (a - b) * phi_hat2;
    }
}

// this returns left jacobian
inline M3D A_matrix(const V3D &v)
{
    M3D I = M3D::Identity();
    const double squaredNorm = v.squaredNorm();
    const double norm = std::sqrt(squaredNorm);

    if (norm < tolerance())
    {
        return I;
    }

    const M3D v_hat = hat(v);
    return I + (1.0 - std::cos(norm)) / squaredNorm * v_hat + (1.0 - std::sin(norm) / norm) / squaredNorm * (v_hat * v_hat);
}

inline M3D Jl_inv(const V3D &phi)
{
    const double eps = 1e-8;
    double theta = phi.norm();

    M3D I = M3D::Identity();
    M3D phi_hat = hat(phi);
    M3D phi_hat2 = phi_hat * phi_hat;

    if (theta < tolerance())
    {
        // Taylor expansion around theta = 0
        return I + 0.5 * phi_hat + (1.0 / 12.0) * phi_hat2;
    }
    else
    {
        double half_theta = 0.5 * theta;
        double cot_half_theta = 1.0 / std::tan(half_theta);

        double A = 1.0 / (theta * theta) - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));

        return I + 0.5 * phi_hat + A * phi_hat2;
    }
}

namespace ekf
{
    template <typename T> // Eigen::Matrix<T, 4, 1> &pca_result
    inline bool esti_plane_pca(const int &k_n, Eigen::Matrix<T, 4, 1> &pca_result, const PointVector &points,
                               const double &planarity_threshold, double &plane_var, V3D &q_ref, bool check_for_existing_normals = false)
    {
        // const size_t neighbours = points.size();
        const size_t &neighbours = k_n; //check if  points.size() is same with k_n
        if (neighbours < 3)
            return false; // Need at least 3 points to define a plane

        // if (check_for_existing_normals) // Check if any neighbor already has a trusted normal
        // if(false)
        // {
        //     for (size_t j = 0; j < neighbours; j++)
        //     {
        //         const auto &p = points[j];

        //         if (p.has_normal == 1)
        //         {
        //             V3D normal(p.nx, p.ny, p.nz);
        //             double n_norm = normal.norm();
        //             if (n_norm < 1e-6)
        //                 continue;

        //             normal.normalize();
        //             V3D q(p.x, p.y, p.z);

        //             q_ref = q;
        //             pca_result.template head<3>() = normal.template cast<T>();
        //             double d = -normal.dot(q);
        //             pca_result(3) = static_cast<T>(d);

        //             plane_var = p.var + LASER_POINT_COV;
        //             // std::cout<<"From cylinder pca_result:"<<pca_result.transpose()<<", plane_var:"<<plane_var<<std::endl;

        //             return true;
        //         }
        //     }
        // }

        V3D centroid(0, 0, 0); // the centroid
        M3D covariance;        // covariance matrix
        covariance.setZero();

        // Regularize
        double lambda_reg = 1e-6;
        covariance = covariance + lambda_reg * Eye3d;

        for (int j = 0; j < neighbours; j++)
        {
            centroid(0) += points[j].x;
            centroid(1) += points[j].y;
            centroid(2) += points[j].z;
        }
        centroid /= neighbours;

        for (int j = 0; j < neighbours; j++)
        {
            const auto &p = points[j];
            V3D diff(p.x - centroid(0), p.y - centroid(1), p.z - centroid(2));
            covariance += diff * diff.transpose();
        }
        covariance /= neighbours;

        // Compute Eigenvalues and Eigenvectors
        Eigen::SelfAdjointEigenSolver<M3D> solver(covariance);

        if (solver.info() != Eigen::Success)
        {
            std::cerr << "Eigen solver failed!" << std::endl;
            throw std::runtime_error("Error: Eigen solver failed!");
            return false;
        }

        const auto &eigenvalues = solver.eigenvalues();
        double lambda0 = eigenvalues(0); // smallest
        double lambda1 = eigenvalues(1);
        double lambda2 = eigenvalues(2);

        double c = lambda0 / (lambda0 + lambda1 + lambda2);

        double eps = .00001; // to avoid some degenerate planes
        if (c > eps && c <= planarity_threshold)
        {
            V3D norm = solver.eigenvectors().col(0); // Smallest eigenvector - plane orientation
            norm.normalize();
            // q_ref = centroid; // guaranteed to lie on the fitted plane
            q_ref = V3D(points[0].x, points[0].y, points[0].z);
            // These are independent, so variances add
            plane_var = lambda0 + LASER_POINT_COV;

            pca_result.template head<3>() = norm.template cast<T>();
            // Compute plane offset d = -(n * centroid)
            double d = -norm.dot(centroid); // plane offset, plane position in space
            // this was just a test double d = -norm.dot(V3D(points[0].x,points[0].y,points[0].z));
            pca_result(3) = static_cast<T>(d);

            return true;
        }

        return false;
    }

};

namespace gnss
{
    V3D computeWeightedAverage(const std::vector<V3D> &measurements, const std::vector<V3D> &covariances);
};

struct landmark
{
    V3D norm;   // the normal of the plane in global frame (normalized)
    double d;   // plane d parameter in world/map frmae
    double var; // plane variance
    V3D q_ref;  // point on the plane
};

struct PointState
{
    landmark lm;
    PointVector neighbours;
    uint8_t valid;
};

inline double huber(double residual, double threshold = 1.0)
{
    double abs_r = std::abs(residual);
    return abs_r <= threshold ? 1.0 : threshold / abs_r;
}

void computeTransformation(const std::vector<V3D> &gnss_points, const std::vector<V3D> &mls_points, M3D &R, V3D &t);

inline const bool time_sort(PointType &x, PointType &y) { return (x.time < y.time); };

struct MeasureGroup // Lidar data and imu measurements for the current process
{
    MeasureGroup()
    {
        lidar_beg_time = 0.0;
        this->lidar.reset(new PointCloudXYZI());
    };
    double lidar_beg_time;
    double lidar_end_time;
    PointCloudXYZI::Ptr lidar;
    std::deque<sensor_msgs::Imu::ConstPtr> imu;

    sensor_msgs::PointCloud2::ConstPtr lidar_msg;
};

template <typename T>
class FixedSizeQueue
{
public:
    explicit FixedSizeQueue(size_t size) : maxSize(size) {}

    void push(const T &item)
    {
        if (queue.size() == maxSize)
        {
            queue.pop_front(); // Remove the oldest item if the queue is full
        }
        queue.push_back(item); // Add the new item
    }

    bool contains(const T &item) const
    {
        return std::find(queue.begin(), queue.end(), item) != queue.end();
    }

    void print() const
    {
        std::cout << "History files: " << std::endl;
        for (const auto &item : queue)
        {
            std::cout << "Filename: " << item << std::endl;
        }
        std::cout << std::endl;
    }

    // private:
    size_t maxSize;
    std::deque<T> queue;
};

template <typename T>
inline auto set_pose6d(const double t, const Eigen::Matrix<T, 3, 1> &a, const Eigen::Matrix<T, 3, 1> &g,
                       const Eigen::Matrix<T, 3, 1> &v, const Eigen::Matrix<T, 3, 1> &p, const Eigen::Matrix<T, 3, 3> &R)
{
    Pose6D rot_kp;
    rot_kp.offset_time = t;
    for (int i = 0; i < 3; i++)
    {
        rot_kp.acc[i] = a(i);
        rot_kp.gyr[i] = g(i);
        rot_kp.vel[i] = v(i);
        rot_kp.pos[i] = p(i);
        for (int j = 0; j < 3; j++)
            rot_kp.rot[i * 3 + j] = R(i, j);
    }
    return std::move(rot_kp);
}

V3D calculateStdDev(const std::vector<V3D> &measurements, const V3D &mean);

double calculateMean(const std::vector<double> &values);

double calculateMedian(std::vector<double> values);

template <typename PointT>
void TransformPoints(const Sophus::SE3 &T, typename pcl::PointCloud<PointT>::Ptr &cloud)
{
    // M3D R = T.so3().matrix();
#ifdef MP_EN
#pragma omp parallel for
#endif
    for (int i = 0; i < cloud->size(); ++i)
    {
        V3D p_src(cloud->points[i].x,
                  cloud->points[i].y,
                  cloud->points[i].z);

        V3D p_transformed = T * p_src;

        cloud->points[i].x = p_transformed.x();
        cloud->points[i].y = p_transformed.y();
        cloud->points[i].z = p_transformed.z();

        // V3D p_n(cloud->points[i].nx,
        //         cloud->points[i].ny,
        //         cloud->points[i].nz);

        // V3D n_transformed = R * p_n;

        // cloud->points[i].nx = n_transformed.x();
        // cloud->points[i].ny = n_transformed.y();
        // cloud->points[i].nz = n_transformed.z();
    }
}

template <typename PointT>
void TransformPoints_no_normal(const Sophus::SE3 &T, typename pcl::PointCloud<PointT>::Ptr &cloud)
{
#ifdef MP_EN
#pragma omp parallel for
#endif
    for (int i = 0; i < cloud->size(); ++i)
    {
        V3D p_src(cloud->points[i].x,
                  cloud->points[i].y,
                  cloud->points[i].z);

        V3D p_transformed = T * p_src;

        cloud->points[i].x = p_transformed.x();
        cloud->points[i].y = p_transformed.y();
        cloud->points[i].z = p_transformed.z();
    }
}

std::vector<std::string> expandBagPattern(const std::string &pattern_path);

bool LoadGNSS2MLS(const std::string &file_path, Sophus::SE3 &T_gnss_to_mls);

bool Hessian_Degeneracy(const std::string &str, Matrix6d &H, bool fix_hessian = true, double min_eigenvalue = 1e-3);



extern double ranging_cov;
extern double angle_cov;
extern double max_voxel_size;
extern int max_layer;
extern double min_eigen_value;
extern int max_cov_points_size;
extern int max_points_size;


#endif