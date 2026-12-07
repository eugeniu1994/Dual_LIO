#ifndef USE_IMU_H1
#define USE_IMU_H1

#include <cmath>
#include <math.h>
#include <deque>
#include <thread>
#include <csignal>
#include <memory> 

#include <utils.h>
#include <Estimator.hpp>

#include <geometry_msgs/Quaternion.h>

#define MIN_INIT_COUNT (10)

class IMU_Class
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    IMU_Class();
    ~IMU_Class();

    void set_param(const V3D &tran, const M3D &rot, const V3D &gyr, const V3D &acc, const V3D &gyr_bias, const V3D &acc_bias);
    virtual void Process(const MeasureGroup &meas, Estimator &kf_state, PointCloudXYZI::Ptr &pcl_un_);

    #ifdef BUILD_SAVE_MODULE
    template <typename PointT>
    void DeSkewAndSave_ConstVel(const Sophus::SE3 &Lidar_wrt_IMU, typename pcl::PointCloud<PointT>::Ptr &frame_out, 
        const Sophus::SE3 &prev_T, const Sophus::SE3 &curr_T, const double &first_point_time, const double &last_point_time);
    
    template <typename PointT>
    pcl::PointCloud<PointT> DeSkewAndSave_IMU(const sensor_msgs::PointCloud2::ConstPtr &cloud_msg, const state &imu_state);
    #endif
    bool imu_need_init_ = true;

    V3D mean_acc, mean_gyr;
    V3D angvel_last, acc_s_last;
    
protected:
    state imu_state;
    Eigen::Matrix<double, noise_size, noise_size> Q;
    V3D cov_acc, cov_gyr;
    V3D cov_acc_scale, cov_gyr_scale;
    V3D cov_bias_gyr, cov_bias_acc;

    M3D Rbw;
    bool b_first_frame_ = true;
    sensor_msgs::ImuConstPtr last_imu_;
    std::vector<Pose6D> IMU_Buffer;
    // extrinsics with LiDAR
    M3D Lidar_R_wrt_IMU;
    V3D Lidar_T_wrt_IMU;

    double start_timestamp_, last_lidar_end_time_;
    int init_iter_num = 1;

    void reset();
    virtual void IMU_init(const MeasureGroup &meas, Estimator &kf_state, int &N);
    virtual void Propagate(const MeasureGroup &meas, Estimator &kf_state, PointCloudXYZI &pcl_out);

    
};

#endif
