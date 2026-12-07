#include "IMU.hpp"

IMU_Class::IMU_Class() : imu_need_init_(true), start_timestamp_(-1)
{
    init_iter_num = 1;
    Q = process_noise_cov();
    cov_acc = V3D(0.1, 0.1, 0.1);
    cov_gyr = V3D(0.1, 0.1, 0.1);
    cov_bias_gyr = V3D(0.0001, 0.0001, 0.0001);
    cov_bias_acc = V3D(0.0001, 0.0001, 0.0001);
    mean_acc = V3D(0, 0, -1.0);
    mean_gyr = V3D(0, 0, 0);
    angvel_last = Zero3d;
    Lidar_T_wrt_IMU = Zero3d;
    Lidar_R_wrt_IMU = Eye3d;
    last_imu_.reset(new sensor_msgs::Imu());
}

IMU_Class::~IMU_Class() {}

void IMU_Class::reset()
{
    ROS_WARN("IMU reset");
    mean_acc = V3D(0, 0, -1.0);
    mean_gyr = V3D(0, 0, 0);
    angvel_last = Zero3d;
    imu_need_init_ = true;
    start_timestamp_ = -1;
    init_iter_num = 1;
    IMU_Buffer.clear();
    last_imu_.reset(new sensor_msgs::Imu());
}

void IMU_Class::set_param(const V3D &tran, const M3D &rot, const V3D &gyr, const V3D &acc, const V3D &gyr_bias, const V3D &acc_bias)
{
    Lidar_T_wrt_IMU = tran;
    Lidar_R_wrt_IMU = rot;
    cov_gyr_scale = gyr;
    cov_acc_scale = acc;
    cov_bias_gyr = gyr_bias;
    cov_bias_acc = acc_bias;
}

void IMU_Class::IMU_init(const MeasureGroup &meas, Estimator &kf_state, int &N)
{
    V3D cur_acc, cur_gyr;

    if (b_first_frame_)
    {
        reset();
        N = 1;
        b_first_frame_ = false;
        const auto &imu_acc = meas.imu.front()->linear_acceleration;
        const auto &gyr_acc = meas.imu.front()->angular_velocity;
        mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
        mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    }

    for (const auto &imu : meas.imu)
    {
        const auto &imu_acc = imu->linear_acceleration;
        const auto &gyr_acc = imu->angular_velocity;
        cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
        cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

        mean_acc += (cur_acc - mean_acc) / N;
        mean_gyr += (cur_gyr - mean_gyr) / N;

        cov_acc = cov_acc * (N - 1.0) / N + (cur_acc - mean_acc).cwiseProduct(cur_acc - mean_acc) / N;
        cov_gyr = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr - mean_gyr) / N / N * (N - 1);

        N++;
    }

    state init_state = kf_state.get_x();

    std::cout << "Initialization will be done with:" << meas.imu.size() << " measurements " << std::endl;

    if (world_orientation)
    {
        // assuming the IMU is mostly stationary.
        V3D sum_acc(0., 0., 0.);
        std::vector<V3D> linear_accelerations; // used later
        for (const auto &imu : meas.imu)
        {
            const auto &imu_acc = imu->linear_acceleration;
            cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
            sum_acc += cur_acc;

            linear_accelerations.emplace_back(
                imu->linear_acceleration.x,
                imu->linear_acceleration.y,
                imu->linear_acceleration.z);
        }

        V3D average_gravity = sum_acc / (double)meas.imu.size(), median_gravity;
        std::cout << "average gravity:" << average_gravity.transpose() << std::endl;
        // Calculate median---------------------------------------------------------
        std::sort(linear_accelerations.begin(), linear_accelerations.end(), [](const V3D &a, const V3D &b)
                  {
                      return a.norm() < b.norm(); // Sort ascending by the norm of the vector
                  });
        size_t size_linear_accelerations = linear_accelerations.size();
        if (size_linear_accelerations % 2 == 0)
        {
            median_gravity = (linear_accelerations[size_linear_accelerations / 2 - 1] + linear_accelerations[size_linear_accelerations / 2]) / 2.0; // Average of middle two
        }
        else
        {
            median_gravity = linear_accelerations[size_linear_accelerations / 2]; // Middle element
        }

        std::cout << "median gravity:" << median_gravity.transpose() << std::endl;
        V3D stdDev = calculateStdDev(linear_accelerations, average_gravity);
        std::cout << "Standard Deviation of gravity: " << stdDev.transpose() << std::endl;
        // TODO - check if stdDev is too big - initialization is not good

        // average_gravity = median_gravity; //try to use median instead of mean

        const V3D &z_axis = average_gravity.normalized();
        V3D x_axis = V3D::UnitX() - z_axis * z_axis.transpose() * V3D::UnitX();
        x_axis = V3D::UnitX() - z_axis * z_axis.dot(V3D::UnitX()); // added later

        x_axis.normalize();
        V3D y_axis = z_axis.cross(x_axis);
        y_axis.normalize();

        Rbw.block<3, 1>(0, 0) = x_axis;
        Rbw.block<3, 1>(0, 1) = y_axis;
        Rbw.block<3, 1>(0, 2) = z_axis;

        std::cout << "Init rotation:\n"
                  << Rbw.transpose() << std::endl;
        V3D eulerAngles = Rbw.eulerAngles(0, 1, 2); // Roll, Pitch, Yaw
        std::cout << "Init rotation to Euler Angles (degrees): \n"
                  << eulerAngles.transpose() * 180.0 / M_PI << std::endl;

        init_state.grav = V3D(0, 0, -G_m_s2);
        init_state.rot = Sophus::SO3(Rbw.transpose());
        if (false) // test now
        {
            V3D z = average_gravity.normalized();
            V3D ref = (std::abs(z.dot(V3D::UnitX())) < 0.999)
                          ? V3D::UnitX()
                          : V3D::UnitY();

            V3D x = (ref - z * z.dot(ref)).normalized();
            V3D y = z.cross(x).normalized();

            M3D R_wb;
            R_wb.col(0) = x;
            R_wb.col(1) = y;
            R_wb.col(2) = z;

            init_state.rot = Sophus::SO3(R_wb);
        }
    }
    else
    {
        Rbw = Eye3d;
        init_state.grav = -mean_acc / mean_acc.norm() * G_m_s2;
    }

    // init_state.bg = mean_gyr; //this might be unstable if not starting from a static position

    std::cout << "System mean gyroscore:" << mean_gyr.transpose() << " m" << std::endl;
    std::cout << "\n Press enter to continue..." << std::endl;
    std::cin.get();

    init_state.offset_T_L_I = Lidar_T_wrt_IMU;
    init_state.offset_R_L_I = Sophus::SO3(Lidar_R_wrt_IMU);
    kf_state.set_x(init_state);

    cov init_P = kf_state.get_P();
    init_P.block(Re_ID, Re_ID, 3, 3) = Eye3d * 0.00001;
    init_P.block(Te_ID, Te_ID, 3, 3) = Eye3d * 0.00001;
    init_P.block(BG_ID, BG_ID, 3, 3) = Eye3d * 0.0001;
    init_P.block(BA_ID, BA_ID, 3, 3) = Eye3d * 0.001;
    init_P.block(G_ID, G_ID, 3, 3) = Eye3d * 0.00001;

    kf_state.set_P(init_P);
    last_imu_ = meas.imu.back();

    Q.block<3, 3>(G_VAR_ID, G_VAR_ID).diagonal() = cov_gyr;
    Q.block<3, 3>(A_VAR_ID, A_VAR_ID).diagonal() = cov_acc;
    Q.block<3, 3>(BG_VAR_ID, BG_VAR_ID).diagonal() = cov_bias_gyr;
    Q.block<3, 3>(BA_VAR_ID, BA_VAR_ID).diagonal() = cov_bias_acc;
}

/// @brief Inlined version of `Sophus::SO3::exp(v).matrix()`.
static inline M3D sophus_exp_mat(const V3D &v)
{
    const double vx = v.x();
    const double vy = v.y();
    const double vz = v.z();
    const double norm_squared = vx * vx + vy * vy + vz * vz;
    const double norm = std::sqrt(norm_squared);
    const double half_norm = norm * 0.5;

    const double real_factor = std::cos(half_norm);
    double imag_factor;
    if (norm < 1e-10)
    {
        imag_factor = 0.5 - 0.0208333 * norm_squared + 0.000260417 * norm_squared * norm_squared;
    }
    else
    {
        imag_factor = std::sin(half_norm) / norm;
    }

    const double w = real_factor;
    const double x = imag_factor * vx;
    const double y = imag_factor * vy;
    const double z = imag_factor * vz;
    const double tx = 2.0 * x;
    const double ty = 2.0 * y;
    const double tz = 2.0 * z;

    M3D m = {};
    double *data = m.data();
    data[0] = 1.0 - (ty * y + tz * z);
    data[3] = tx * y - tz * w;
    data[6] = tx * z + ty * w;

    data[1] = tx * y + tz * w;
    data[4] = 1.0 - (tx * x + tz * z);
    data[7] = ty * z - tx * w;

    data[2] = tx * z - ty * w;
    data[5] = ty * z + tx * w;
    data[8] = 1.0 - (tx * x + ty * y);
    return m;
}


const bool time_list(PointType &x, PointType &y) {return (x.time < y.time);};


void IMU_Class::Propagate(const MeasureGroup &meas, Estimator &kf_state, PointCloudXYZI &pcl_out)
{
    auto v_imu = meas.imu;
    v_imu.push_front(last_imu_);

    const double &imu_end_time = v_imu.back()->header.stamp.toSec();
    const double &pcl_beg_time = meas.lidar_beg_time;
    const double &pcl_end_time = meas.lidar_end_time;
    const double &imu_beg_time = v_imu.front()->header.stamp.toSec();

    double dt = pcl_end_time - pcl_beg_time;
    if (dt < 0)
    {
        throw std::invalid_argument("Negative pcl_dt time");
    }

    pcl_out = *(meas.lidar);
    // Sort the point cloud by the timestamp if not sorted already
    // sort(pcl_out.points.begin(), pcl_out.points.end(), time_list); // sort by timestamp

    imu_state = kf_state.get_x();

    IMU_Buffer.clear();
    IMU_Buffer.push_back(set_pose6d(0.0, acc_s_last, angvel_last, imu_state.vel, imu_state.pos, imu_state.rot.matrix()));

    V3D pos_imu, vel_imu, angvel_avr, acc_avr, acc_imu;
    M3D R_imu;

    input in;
    for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++)
    {
        auto &&head = *(it_imu);
        auto &&tail = *(it_imu + 1);

        if (tail->header.stamp.toSec() < last_lidar_end_time_)
            continue;

        angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
            0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
            0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
        acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
            0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
            0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

        acc_avr = acc_avr * G_m_s2 / mean_acc.norm();

       

        if (head->header.stamp.toSec() < last_lidar_end_time_)
        {
            dt = tail->header.stamp.toSec() - last_lidar_end_time_;
        }
        else
        {
            dt = tail->header.stamp.toSec() - head->header.stamp.toSec();
        }

        in.acc = acc_avr;
        in.gyro = angvel_avr;

        kf_state.predict(dt, Q, in);
        imu_state = kf_state.get_x();

        angvel_last = V3D(tail->angular_velocity.x, tail->angular_velocity.y, tail->angular_velocity.z) - imu_state.bg;
        acc_s_last = V3D(tail->linear_acceleration.x, tail->linear_acceleration.y, tail->linear_acceleration.z) * G_m_s2 / mean_acc.norm();

        acc_s_last = imu_state.rot * (acc_s_last - imu_state.ba) + imu_state.grav;

        double &&offs_t = tail->header.stamp.toSec() - pcl_beg_time;
        IMU_Buffer.push_back(set_pose6d(offs_t, acc_s_last, angvel_last, imu_state.vel, imu_state.pos, imu_state.rot.matrix()));
    }

    dt = pcl_end_time - imu_end_time;

    if (dt > 0)
    {
        // extrapolate forward with last known input
        kf_state.predict(dt, Q, in); // Predict the IMU state at the end of the scan
        imu_state = kf_state.get_x();
    }
    else
    {
        imu_state = kf_state.get_x();
    }

    last_imu_ = meas.imu.back();
    last_lidar_end_time_ = pcl_end_time;

    

    const M3D end_R_T = imu_state.rot.matrix().transpose();
    const M3D R_L2I = imu_state.offset_R_L_I.matrix();
    const M3D R_I2L = imu_state.offset_R_L_I.matrix().transpose();

    const M3D R_I2L_end_T = R_I2L * end_R_T;
    const V3D t_offset_T_L_I_R_I2L = R_I2L * imu_state.offset_T_L_I;

    if (true)
    {
        const auto start = std::chrono::steady_clock::now();
        auto it_pcl = pcl_out.points.end() - 1;

        for (auto it_kp = IMU_Buffer.end() - 1; it_kp != IMU_Buffer.begin(); it_kp--)
        {
            auto head = it_kp - 1;
            auto tail = it_kp;
            R_imu << MAT_FROM_ARRAY(head->rot);
            vel_imu << VEC_FROM_ARRAY(head->vel);
            pos_imu << VEC_FROM_ARRAY(head->pos);
            acc_imu << VEC_FROM_ARRAY(tail->acc);
            angvel_avr << VEC_FROM_ARRAY(tail->gyr);

            for (; it_pcl >= pcl_out.points.begin() && it_pcl->time > head->offset_time; --it_pcl)
            {
                const double pdt = it_pcl->time - head->offset_time;

                M3D R_i(R_imu * sophus_exp_mat(angvel_avr * pdt));
                V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
                V3D T_ei(pos_imu + vel_imu * pdt + 0.5 * acc_imu * pdt * pdt - imu_state.pos);
                V3D P_compensate = R_I2L_end_T * (R_i * (R_L2I * P_i + imu_state.offset_T_L_I) + T_ei) - t_offset_T_L_I_R_I2L;


                // iter->intensity = (P_compensate - P_i).norm(); // to visualize the motion-correction magnitude
                // it_pcl->intensity = 10000;

                it_pcl->x = P_compensate(0);
                it_pcl->y = P_compensate(1);
                it_pcl->z = P_compensate(2);
            }
        }
        const auto end = std::chrono::steady_clock::now();
        const double duration_ms1 = std::chrono::duration<double, std::milli>(end - start).count();
        std::cout << "duration_ms1 (imu motion compensation):" << duration_ms1 << std::endl;
    }

    if(false){
        // const auto start = std::chrono::steady_clock::now();

        auto iter_start = pcl_out.points.end() - 1;
        auto iter_end = pcl_out.points.end();
        for (auto it_kp = IMU_Buffer.end() - 1; it_kp != IMU_Buffer.begin(); it_kp--)
        {
            auto head = it_kp - 1;
            auto tail = it_kp;
            R_imu << MAT_FROM_ARRAY(head->rot);
            vel_imu << VEC_FROM_ARRAY(head->vel);
            pos_imu << VEC_FROM_ARRAY(head->pos);
            acc_imu << VEC_FROM_ARRAY(tail->acc);
            angvel_avr << VEC_FROM_ARRAY(tail->gyr);

            while (iter_start != pcl_out.points.begin())
            {
                if (iter_start->time <= head->offset_time)
                {
                    break;
                }
                --iter_start;
            }

            for (auto iter = iter_start; iter < iter_end; ++iter)
            {
                const double pdt = iter->time - head->offset_time;

                M3D R_i(R_imu * sophus_exp_mat(angvel_avr * pdt));
                V3D P_i(iter->x, iter->y, iter->z);
                V3D T_ei(pos_imu + vel_imu * pdt + 0.5 * acc_imu * pdt * pdt - imu_state.pos);
                V3D P_compensate = R_I2L_end_T * (R_i * (R_L2I * P_i + imu_state.offset_T_L_I) + T_ei) - t_offset_T_L_I_R_I2L;

                // iter->intensity = (P_compensate - P_i).norm(); // to visualize the motion-correction magnitude

                iter->intensity = 10000;

                iter->x = P_compensate(0);
                iter->y = P_compensate(1);
                iter->z = P_compensate(2);
            }

            iter_end = iter_start;
        }

        // const auto end = std::chrono::steady_clock::now();
        // const double duration_ms2 = std::chrono::duration<double, std::milli>(end - start).count();
        // std::cout << "duration_ms2:" << duration_ms2 << std::endl;
    }
}

void IMU_Class::Process(const MeasureGroup &meas, Estimator &kf_state, PointCloudXYZI::Ptr &pcl_un_)
{
    if (meas.imu.empty())
    {
        std::cout << "Empty IMU list" << std::endl;
        *pcl_un_ = *meas.lidar;
        return;
    };
    ROS_ASSERT(meas.lidar != nullptr);

    if (imu_need_init_)
    {
        std::cout << "IMU_init from the raw acceleration values ..." << std::endl;
        IMU_init(meas, kf_state, init_iter_num);

        imu_need_init_ = true;
        last_imu_ = meas.imu.back();
        if (init_iter_num > MIN_INIT_COUNT)
        {
            imu_need_init_ = false;

            cov_acc = cov_acc_scale;
            cov_gyr = cov_gyr_scale;

            Q.block<3, 3>(G_VAR_ID, G_VAR_ID).diagonal() = cov_gyr;
            Q.block<3, 3>(A_VAR_ID, A_VAR_ID).diagonal() = cov_acc;
            Q.block<3, 3>(BG_VAR_ID, BG_VAR_ID).diagonal() = cov_bias_gyr;
            Q.block<3, 3>(BA_VAR_ID, BA_VAR_ID).diagonal() = cov_bias_acc;
            ROS_INFO("IMU Initialization Done");
        }
        else
        {
            std::cout << "\n\n Not enough IMU,  only:" << init_iter_num << std::endl;
        }

        return;
    }

    Propagate(meas, kf_state, *pcl_un_);
}

#ifdef BUILD_SAVE_MODULE
template void IMU_Class::DeSkewAndSave_ConstVel<hesai_ros::Point>(
    const Sophus::SE3 &Lidar_wrt_IMU,
    pcl::PointCloud<hesai_ros::Point>::Ptr &frame,
    const Sophus::SE3 &prev_, const Sophus::SE3 &curr_,
    const double &first_point_time, const double &last_point_time);

template pcl::PointCloud<hesai_ros::Point> IMU_Class::DeSkewAndSave_IMU<hesai_ros::Point>(const sensor_msgs::PointCloud2::ConstPtr &cloud_msg, const state &imu_state);

template <typename PointT>
pcl::PointCloud<PointT> IMU_Class::DeSkewAndSave_IMU(const sensor_msgs::PointCloud2::ConstPtr &cloud_msg, const state &imu_state)
{
    pcl::PointCloud<PointT> pcl_out;
    pcl::fromROSMsg(*cloud_msg, pcl_out);

    auto iter_start = pcl_out.points.end() - 1;
    auto iter_end = pcl_out.points.end();

    const M3D end_R_T = imu_state.rot.matrix().transpose();
    const M3D R_L2I = imu_state.offset_R_L_I.matrix();
    const M3D R_I2L = imu_state.offset_R_L_I.matrix().transpose();

    const M3D R_I2L_end_T = R_I2L * end_R_T;
    const V3D t_offset_T_L_I_R_I2L = R_I2L * imu_state.offset_T_L_I;

    V3D pos_imu, vel_imu, angvel_avr, acc_avr, acc_imu;
    M3D R_imu;

    double t0 = pcl_out.points.front().timestamp;

    std::cout << "Deskew for Hesai, IMU_Buffer:" << IMU_Buffer.size() << ", first_point_time:" << t0 << std::endl;

    for (auto it_kp = IMU_Buffer.end() - 1; it_kp != IMU_Buffer.begin(); it_kp--)
    {
        auto head = it_kp - 1;
        auto tail = it_kp;
        R_imu << MAT_FROM_ARRAY(head->rot);
        vel_imu << VEC_FROM_ARRAY(head->vel);
        pos_imu << VEC_FROM_ARRAY(head->pos);
        acc_imu << VEC_FROM_ARRAY(tail->acc);
        angvel_avr << VEC_FROM_ARRAY(tail->gyr);

        while (iter_start != pcl_out.points.begin())
        {
            if ((iter_start->timestamp - t0) <= head->offset_time)
            {
                break;
            }
            --iter_start;
        }

        for (auto iter = iter_start; iter < iter_end; ++iter)
        {
            const double pdt = (iter->timestamp - t0) - head->offset_time;

            M3D R_i(R_imu * sophus_exp_mat(angvel_avr * pdt));
            V3D P_i(iter->x, iter->y, iter->z);
            V3D T_ei(pos_imu + vel_imu * pdt + 0.5 * acc_imu * pdt * pdt - imu_state.pos);
            V3D P_compensate = R_I2L_end_T * (R_i * (R_L2I * P_i + imu_state.offset_T_L_I) + T_ei) - t_offset_T_L_I_R_I2L;

            V3D global_position = imu_state.rot.matrix() * (R_L2I * P_compensate + imu_state.offset_T_L_I) + imu_state.pos;

            iter->x = global_position(0);
            iter->y = global_position(1);
            iter->z = global_position(2);
        }

        iter_end = iter_start;
    }

    return pcl_out;
}

template <typename PointT>
void IMU_Class::DeSkewAndSave_ConstVel(const Sophus::SE3 &Lidar_wrt_IMU, typename pcl::PointCloud<PointT>::Ptr &frame,
                                       const Sophus::SE3 &prev_w, const Sophus::SE3 &curr_w,
                                       const double &first_point_time, const double &last_point_time)
{
    std::cout << "DeSkewAndSave_ConstVel frame:" << frame->size() << std::endl;

    if (!frame || frame->empty())
        return;
    const size_t N = frame->size();

    // std::cout << "first_point_time:" << first_point_time << ", last_point_time:" << last_point_time << std::endl;

    auto delta_pose = (prev_w.inverse() * curr_w).log();
    double dt = last_point_time - first_point_time;
    if (std::abs(dt) < 1e-9)
        return;

#ifdef MP_EN
#pragma omp parallel for schedule(static) num_threads(NUM_THREADS)
// #pragma omp parallel for
#endif
    for (int i = 0; i < N; i++)
    {
        V3D P_l(frame->points[i].x, frame->points[i].y, frame->points[i].z);
        // LiDAR -> IMU
        V3D P_i = Lidar_wrt_IMU * P_l;

        const double s = (frame->points[i].timestamp - first_point_time) / dt; // should be in [0,1]
        // Interpolated world pose at point capture time (body-frame interpolation)
        const Sophus::SE3 pose_at_ti = prev_w * Sophus::SE3::exp(s * delta_pose);

        V3D P_w = pose_at_ti * P_i; // georeferenced to world

        // V3D P_end_imu = curr_w.inverse() * P_w;           // back to IMU frame at end
        // V3D P_end_lidar = R_I2L * (P_end_imu - T_L2I);   // back to LiDAR frame

        frame->points[i].x = P_w(0);
        frame->points[i].y = P_w(1);
        frame->points[i].z = P_w(2);
    }
}
#endif