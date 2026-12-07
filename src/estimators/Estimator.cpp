#include "Estimator.hpp"

// Initialization of noise covariance Q
Eigen::Matrix<double, noise_size, noise_size> process_noise_cov()
{
    // some defualt values for Q
    //  gyroscope variance, acceleration variance, bias gyro var, bias acc var
    Eigen::Matrix<double, noise_size, noise_size> Q = Eigen::MatrixXd::Zero(noise_size, noise_size);
    Q.block<3, 3>(G_VAR_ID, G_VAR_ID) = 0.0001 * Eye3d;    // cov gyro
    Q.block<3, 3>(A_VAR_ID, A_VAR_ID) = 0.0001 * Eye3d;    // cov acc
    Q.block<3, 3>(BG_VAR_ID, BG_VAR_ID) = 0.00001 * Eye3d; // cov_bias_gyro
    Q.block<3, 3>(BA_VAR_ID, BA_VAR_ID) = 0.00001 * Eye3d; // cov_bias_acc
    return Q;
}

Eigen::Matrix<double, state_size, 1> f(state s, input in)
{
    Eigen::Matrix<double, state_size, 1> result = Eigen::Matrix<double, state_size, 1>::Zero();
    V3D omega = in.gyro - s.bg; // bias free angular velocity

    // bias free acceleration transform to the world frame
    V3D a_inertial = s.rot.matrix() * (in.acc - s.ba);
    for (int i = 0; i < 3; i++)
    {
        result(i + P_ID) = s.vel[i]; // prev state vel (constant vel model) - Euler integration
        // result(i + P_ID) = s.vel[i] + a_inertial[i] * dt                 - too noisy acc might fuck it up
        result(i + R_ID) = omega[i];                  // Angular velocity
        result(i + V_ID) = a_inertial[i] + s.grav[i]; // gravity-free acceleration
    }

    // std::cout<<"\nf: a raw:"<<in.acc.transpose()<<", a_inertial:"<<a_inertial.transpose()<<", s.grav:"<<s.grav.transpose()<<std::endl;
    // std::cout<<"result(i + V_ID):"<<result.block<3, 1>(V_ID,0).transpose()<<std::endl;
    return result;
}

Eigen::Matrix<double, state_size, state_size> df_dx(state s, input in)
{
    Eigen::Matrix<double, state_size, state_size> cov = Eigen::Matrix<double, state_size, state_size>::Zero();

    cov.block<3, 3>(P_ID, V_ID) = Eye3d;
    cov.block<3, 3>(R_ID, BG_ID) = -Eye3d;
    V3D acc_ = in.acc - s.ba;
    cov.block<3, 3>(V_ID, R_ID) = -s.rot.matrix() * Sophus::SO3::hat(acc_);
    cov.block<3, 3>(V_ID, BA_ID) = -s.rot.matrix();
    cov.block<3, 3>(V_ID, G_ID) = Eye3d;
    return cov;
}

Eigen::Matrix<double, state_size, noise_size> df_dw(state s, input in)
{
    Eigen::Matrix<double, state_size, noise_size> cov = Eigen::Matrix<double, state_size, noise_size>::Zero();
    cov.block<3, 3>(R_ID, G_VAR_ID) = -Eye3d;
    cov.block<3, 3>(V_ID, A_VAR_ID) = -s.rot.matrix();
    cov.block<3, 3>(BG_ID, BG_VAR_ID) = Eye3d;
    cov.block<3, 3>(BA_ID, BA_VAR_ID) = Eye3d;

    return cov;
}

state Estimator::get_x()
{
    return x_;
}

cov Estimator::get_P()
{
    return P_;
}

cov Estimator::get_Fx()
{
    return Fx;
}

void Estimator::set_x(state &input_state)
{
    x_ = input_state;
}

void Estimator::set_P(cov &input_cov)
{
    P_ = input_cov;
}

//  right update   x = x * exp(dx)
state Estimator::boxplus(state x, vectorized_state f_)
{
    state x_r;

    x_r.rot = x.rot * Sophus::SO3::exp(f_.block<3, 1>(R_ID, 0));
    x_r.pos = x.pos + f_.block<3, 1>(P_ID, 0);

    x_r.offset_R_L_I = x.offset_R_L_I * Sophus::SO3::exp(f_.block<3, 1>(Re_ID, 0));
    x_r.offset_T_L_I = x.offset_T_L_I + f_.block<3, 1>(Te_ID, 0);

    x_r.vel = x.vel + f_.block<3, 1>(V_ID, 0);
    x_r.bg = x.bg + f_.block<3, 1>(BG_ID, 0);
    x_r.ba = x.ba + f_.block<3, 1>(BA_ID, 0);
    x_r.grav = x.grav + f_.block<3, 1>(G_ID, 0);

    return x_r;
}

vectorized_state Estimator::boxminus(state x1, state x2)
{
    vectorized_state x_r = vectorized_state::Zero();

    // rotation and translation are weakly coupled
    x_r.block<3, 1>(P_ID, 0) = x1.pos - x2.pos;
    x_r.block<3, 1>(R_ID, 0) = Sophus::SO3(x2.rot.matrix().transpose() * x1.rot.matrix()).log();

    x_r.block<3, 1>(Re_ID, 0) = Sophus::SO3(x2.offset_R_L_I.matrix().transpose() * x1.offset_R_L_I.matrix()).log();
    x_r.block<3, 1>(Te_ID, 0) = x1.offset_T_L_I - x2.offset_T_L_I;

    x_r.block<3, 1>(V_ID, 0) = x1.vel - x2.vel;
    x_r.block<3, 1>(BG_ID, 0) = x1.bg - x2.bg;
    x_r.block<3, 1>(BA_ID, 0) = x1.ba - x2.ba;
    x_r.block<3, 1>(G_ID, 0) = x1.grav - x2.grav;

    return x_r;
}

void Estimator::predict(double &dt, Eigen::Matrix<double, noise_size, noise_size> &Q, const input &i_in)
{
    vectorized_state f_ = f(x_, i_in);
    Fx = df_dx(x_, i_in);
    Eigen::Matrix<double, state_size, noise_size> Fw = df_dw(x_, i_in);

    x_ = boxplus(x_, f_ * dt);
    Fx = cov::Identity() + Fx * dt; // add the missing identity and dt

    V3D seg_SO3 = f_.block<3, 1>(R_ID, 0) * dt;
    // M3D A = A_matrix(seg_SO3);
    Fx.block<3, 3>(R_ID, R_ID) = Sophus::SO3::exp(-1 * seg_SO3).matrix();
    Fx.block<3, 3>(R_ID, BG_ID) = -J_right(seg_SO3) * dt; // same as Jr(phi) = Jl(phi).T  // -A.transpose() * dt;
    Fw.block<3, 3>(R_ID, G_VAR_ID) = -J_right(seg_SO3);   // dt is added later // -A.transpose();

    P_ = (Fx)*P_ * (Fx).transpose() + (dt * Fw) * Q * (dt * Fw).transpose();

    // {
    //     V3D acc_unbias = i_in.acc - x_.ba;
    //     V3D omega = in.gyro - s.bg; // bias free angular velocity
    //     M3D R = x_.rot.matrix();

    //     Fx.block<3,3>(P_ID, V_ID) = Eye3d * dt;
    //     // Fx.block<3,3>(P_ID, R_ID) = -0.5 * R * Sophus::SO3::hat(acc_unbias) * dt * dt;
    //     // Fx.block<3,3>(P_ID, BA_ID) = -0.5 * R * dt * dt;
    //     // Fx.block<3,3>(P_ID, G_ID) =  0.5 * Eye3d * dt * dt;
    // }
}

//----------------------------------------------------------------------------------------------

constexpr int max_points = 50000; // this should be adjusted to allocate more memory for more points VLS128

static std::vector<PointState> MLS_States(max_points);
static std::vector<PointState> ALS_States(max_points);
static std::vector<PointState> LC_States(max_points);
static std::vector<PointState> Dual_MLS_States(max_points);

void MAP_::PublishPlaneNormals(ros::Publisher &mls_pub, ros::Publisher &mls_dual_pub, ros::Publisher &als_pub, ros::Publisher &lc_pub, const double time_sec, const int N, const double normal_length)
{
    const bool publish_mls = (mls_pub.getNumSubscribers() > 0);
    const bool publish_mls_dual = (mls_dual_pub.getNumSubscribers() > 0);
    const bool publish_als = (als_pub.getNumSubscribers() > 0);
    const bool publish_lc = (lc_pub.getNumSubscribers() > 0);

    if (!publish_mls && !publish_als && !publish_lc && !publish_mls_dual)
        return;

    auto initMarker = [&](const std::string &ns, const int id, const float r, const float g, const float b, const std::string frame_id)
    {
        visualization_msgs::Marker marker;

        marker.header.frame_id = frame_id; //"world";
        marker.header.stamp = ros::Time(time_sec);

        marker.ns = ns;
        marker.id = id;
        marker.type = visualization_msgs::Marker::LINE_LIST;
        marker.action = visualization_msgs::Marker::ADD;

        marker.pose.orientation.w = 1.0;

        marker.scale.x = 0.05; // line width

        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = 1.0;

        marker.lifetime = ros::Duration(0.0);

        return marker;
    };

    visualization_msgs::Marker mls_marker;
    visualization_msgs::Marker mls_dual_marker;
    visualization_msgs::Marker als_marker;
    visualization_msgs::Marker lc_marker;

    if (publish_mls)
        mls_marker = initMarker("MLS_normals", 0, 0.0f, 1.0f, 0.0f, "world"); // green

    if (publish_mls_dual)
        mls_dual_marker = initMarker("MLS_dual_normals", 0, 1.0f, 1.0f, 1.0f, "world"); // white

    if (publish_als)
        als_marker = initMarker("ALS_normals", 0, 1.0f, 1.0f, 0.0f, "world"); // yellow

    if (publish_lc)
        lc_marker = initMarker("LC_normals", 0, 1.0f, 0.0f, 0.0f, "world"); // red

    for (int i = 0; i < N; ++i)
    {
        // MLS
        if (publish_mls && MLS_States[i].valid && !MLS_States[i].neighbours.empty())
        {
            const PointType &p = MLS_States[i].neighbours.front();
            const V3D &n = MLS_States[i].lm.norm;

            geometry_msgs::Point p0, p1;

            p0.x = p.x;
            p0.y = p.y;
            p0.z = p.z;

            p1.x = p.x + normal_length * n.x();
            p1.y = p.y + normal_length * n.y();
            p1.z = p.z + normal_length * n.z();
            // std::cout<<"point  x:"<<p.x<<", y:"<<p.y<<", z:"<<p.z<<std::endl;
            // std::cout<<"normal "<<n.transpose()<<std::endl;

            mls_marker.points.push_back(p0);
            mls_marker.points.push_back(p1);
        }

        // MLS-dual
        if (publish_mls_dual && Dual_MLS_States[i].valid && !Dual_MLS_States[i].neighbours.empty())
        {
            const auto &l = Dual_MLS_States[i].lm;

            const V3D &q_L = l.q_ref;
            const V3D &n_L = l.norm;

            const V3D q_I = x_.offset_R_L_I * q_L + x_.offset_T_L_I;
            const V3D n_I = x_.offset_R_L_I * n_L;

            const V3D q_W = x_.rot * q_I + x_.pos;

            V3D n_W = x_.rot * n_I;

            geometry_msgs::Point p0;
            geometry_msgs::Point p1;

            p0.x = q_W.x();
            p0.y = q_W.y();
            p0.z = q_W.z();

            p1.x = q_W.x() + normal_length * n_W.x();
            p1.y = q_W.y() + normal_length * n_W.y();
            p1.z = q_W.z() + normal_length * n_W.z();

            mls_dual_marker.points.push_back(p0);
            mls_dual_marker.points.push_back(p1);
        }

        // ALS
        if (publish_als && ALS_States[i].valid && !ALS_States[i].neighbours.empty())
        {
            const PointType &p = ALS_States[i].neighbours.front();
            const V3D &n = ALS_States[i].lm.norm;

            geometry_msgs::Point p0, p1;

            p0.x = p.x;
            p0.y = p.y;
            p0.z = p.z;

            p1.x = p.x + normal_length * n.x();
            p1.y = p.y + normal_length * n.y();
            p1.z = p.z + normal_length * n.z();

            als_marker.points.push_back(p0);
            als_marker.points.push_back(p1);
        }

        // LC
        if (publish_lc && LC_States[i].valid && !LC_States[i].neighbours.empty())
        {
            const PointType &p = LC_States[i].neighbours.front();
            const V3D &n = LC_States[i].lm.norm;

            geometry_msgs::Point p0, p1;

            p0.x = p.x;
            p0.y = p.y;
            p0.z = p.z;

            p1.x = p.x + normal_length * n.x();
            p1.y = p.y + normal_length * n.y();
            p1.z = p.z + normal_length * n.z();

            lc_marker.points.push_back(p0);
            lc_marker.points.push_back(p1);
        }
    }

    if (publish_mls)
    {
        mls_pub.publish(mls_marker);
        std::cout << "Publish MLS normals:" << mls_marker.points.size() / 2 << std::endl;
    }

    if (publish_mls_dual)
    {
        mls_dual_pub.publish(mls_dual_marker);
        std::cout << "Publish MLS-dual normals:" << mls_dual_marker.points.size() / 2 << std::endl;
    }

    if (publish_als)
        als_pub.publish(als_marker);

    if (!use_trees)
    {
        if (publish_lc)
            lc_pub.publish(lc_marker);
    }

    // ROS_WARN_STREAM("MLS points: " << mls_marker.points.size());
    // ROS_WARN_STREAM("ALS points: " << als_marker.points.size());
    // ROS_WARN_STREAM("LC points: " << lc_marker.points.size());
}

std::tuple<cov, vectorized_state> BuildLinearSystem_SE3(const Sophus::SE3 &predicted_se3, const Sophus::SE3 &measured_se3,
                                                        const V3D &std_pos_m, const V3D &std_rot_deg)
{
    cov H = cov::Zero();
    vectorized_state b = vectorized_state::Zero();

    // Convert rotation stddevs to radians
    V3D std_rot_rad = std_rot_deg * M_PI / 180.0;
    Matrix6d R = Matrix6d::Identity();
    R.block<3, 3>(P_ID, P_ID) = std_pos_m.array().square().matrix().asDiagonal();   // Position covariance
    R.block<3, 3>(R_ID, R_ID) = std_rot_rad.array().square().matrix().asDiagonal(); // Orientation covariance

    Vector6d r = Vector6d::Zero();
    // r = z - h(x)
    r.block<3, 1>(P_ID, 0) = measured_se3.translation() - predicted_se3.translation();                                  // z.pos - x.pos
    r.block<3, 1>(R_ID, 0) = Sophus::SO3(predicted_se3.so3().matrix().transpose() * measured_se3.so3().matrix()).log(); // log(z - h(x)) = h(x).T * z

    // r = h(x) - z
    // r.block<3, 1>(P_ID, 0) = predicted_se3.translation() - measured_se3.translation(); //( r = h-z )
    // r.block<3, 1>(R_ID, 0) = Sophus::SO3(measured_se3.so3().matrix().transpose() * predicted_se3.so3().matrix()).log();

    double maha = std::sqrt(r.transpose() * R.inverse() * r);
    double kernel_weight = huber(maha, robust_sigma);
    Matrix6d W = kernel_weight * R.inverse();

    // dh/dx
    Eigen::Matrix<double, 6, state_size> J_se3 = Eigen::Matrix<double, 6, state_size>::Zero();
    J_se3.block<3, 3>(P_ID, P_ID) = Eye3d;
    J_se3.block<3, 3>(R_ID, R_ID) = Eye3d;

    H.noalias() = J_se3.transpose() * W * J_se3;
    b.noalias() = J_se3.transpose() * W * r;

    return {H, b};
}

//------------------------------------------------------------------------------------------------------

void MAP_::setLocalPoints(PointCloudXYZI::Ptr &cloud, int scan_id)
{
    //     Sophus::SE3 lidar_to_imu = Sophus::SE3(x_.offset_R_L_I, x_.offset_T_L_I);
    // #ifdef MP_EN
    // #pragma omp parallel for
    // #endif
    //     for (int i = 0; i < cloud->size(); ++i)
    //     {
    //         V3D p_src(cloud->points[i].x,
    //                   cloud->points[i].y,
    //                   cloud->points[i].z);

    //         V3D p_transformed = lidar_to_imu * p_src;

    //         cloud->points[i].x_i = p_transformed.x();
    //         cloud->points[i].y_i = p_transformed.y();
    //         cloud->points[i].z_i = p_transformed.z();
    //     }
}

void MAP_::update_SE3(int maximum_iter, const Sophus::SE3 &measured_se3, const V3D &se3_std_pos_m, const V3D &se3_std_rot_deg)
{
    // std::cout<<"\n\nupdate_SE3\n\n"<<std::endl;

    obj_struct status;
    status.valid = true;
    status.converge = true;

    int converged_times = 0;
    state x = x_;            // Current estimate
    state x_prop = x_;       // Prior mean
    cov P_prop = P_;         // Prior covariance
    cov Pinv = P_.inverse(); // 24x24
    cov Jp = cov::Identity();

    int iteration_finished = 0;
    for (int iter = 0; iter < maximum_iter; ++iter)
    {
        iteration_finished = iter;

        cov JTJ = cov::Zero();
        vectorized_state JTr = vectorized_state::Zero();

        const Sophus::SE3 &predicted_absolute_se3 = Sophus::SE3(x.rot, x.pos);
        const auto &[JTJ_se3, JTr_se3] = BuildLinearSystem_SE3(predicted_absolute_se3, measured_se3, se3_std_pos_m, se3_std_rot_deg);
        JTJ += JTJ_se3;
        JTr += JTr_se3;

        // PRIOR RESIDUAL
        vectorized_state e = boxminus(x, x_prop);
        V3D phi = e.block<3, 1>(R_ID, 0);

        cov Lambda;
        vectorized_state g;

        Jp.block<3, 3>(R_ID, R_ID) = Jr_inv(phi);

        // MAP NORMAL EQUATIONS
        Lambda = JTJ + Jp.transpose() * Pinv * Jp;
        g = JTr - Jp.transpose() * Pinv * e;

        vectorized_state dx = Lambda.ldlt().solve(g);
        // Update state
        x = boxplus(x, dx);

        // CONVERGENCE CHECK
        status.converge = true;
        for (int j = 0; j < state_size; ++j)
        {
            if (std::fabs(dx[j]) > ESTIMATION_THRESHOLD_)
            {
                status.converge = false;
                break;
            }
        }

        if (status.converge)
        {
            converged_times++;
        }

        if (converged_times > 1 || iter == maximum_iter - 1)
        {
            e = boxminus(x, x_prop);

            phi = e.block<3, 1>(R_ID, 0);

            Jp.block<3, 3>(R_ID, R_ID) = Jr_inv(phi);

            // Final posterior covariance
            cov Lambda_final = JTJ + Jp.transpose() * Pinv * Jp;
            P_ = Lambda_final.inverse();

            // Symmetrize
            P_ = 0.5 * (P_ + P_.transpose());

            x_ = x;
            break;
        }
    }

    std::cout << "update in " << iteration_finished << "/" << maximum_iter << " iterations, converged_times: " << converged_times << std::endl;
}

//------------------------------------------------------------------------

const bool use_body_cov = false; // true;

inline Eigen::Matrix3d calcBodyVar(const Eigen::Vector3d &point_sensor,double range_std,double angle_std_deg)
{
    const double range = point_sensor.norm();

    const Eigen::Vector3d direction = point_sensor / range;

    // orthonormal vectors perpendicular to the ray.
    Eigen::Vector3d helper =
        (std::abs(direction.z()) < 0.9)
            ? Eigen::Vector3d::UnitZ()
            : Eigen::Vector3d::UnitX();

    Eigen::Vector3d n1 = direction.cross(helper).normalized();
    Eigen::Vector3d n2 = direction.cross(n1).normalized();

    Eigen::Matrix<double, 3, 2> N;
    N.col(0) = n1;
    N.col(1) = n2;

    const double angle_std_rad =  angle_std_deg * M_PI / 180.0;

    const double range_var = range_std * range_std;
    const double angular_var = std::pow(std::sin(angle_std_rad), 2);

    const Eigen::Matrix3d radial_cov = range_var * direction * direction.transpose();

    const Eigen::Matrix3d tangential_cov = range * range * angular_var * N * N.transpose();

    return radial_cov + tangential_cov;
}

template <typename PointT>
PointCovVector transformCloudWithCovariances(const pcl::PointCloud<PointT> &cloud_sensor, const Sophus::SE3 &T_world_sensor,
                                             double range_std = 0.01, double angle_std_deg = 0.01)
{
    PointCovVector output;
    output.reserve(cloud_sensor.size());

    const Eigen::Matrix3d R_world_sensor = T_world_sensor.so3().matrix();

    for (const auto &pcl_point : cloud_sensor.points)
    {
        const Eigen::Vector3d point_sensor(pcl_point.x, pcl_point.y, pcl_point.z);

        PointWithCovariance item;

        item.point_sensor = point_sensor;
        item.covariance_sensor = calcBodyVar(point_sensor, range_std, angle_std_deg);

        item.point_world = T_world_sensor * point_sensor;

        item.covariance_world = R_world_sensor * item.covariance_sensor * R_world_sensor.transpose();

        output.emplace_back(item);
    }

    return output;
}

void publishPointsAndCovariances(const PointCovVector &data, const std::string &world_frame,
                                 const ros::Time &stamp, ros::Publisher &cloud_pub, ros::Publisher &covariance_pub,
                                 int marker_stride = 20,
                                 double sigma_scale = 3.0, double minimum_axis_size = 0.005)
{
    pcl::PointCloud<pcl::PointXYZRGB> cloud_world;
    cloud_world.reserve(data.size());

    for (const auto &item : data)
    {
        pcl::PointXYZRGB point;
        point.x = static_cast<float>(item.point_world.x());
        point.y = static_cast<float>(item.point_world.y());
        point.z = static_cast<float>(item.point_world.z());

        point.r = 255;
        point.g = 255;
        point.b = 255;

        cloud_world.push_back(point);
    }

    cloud_world.width = cloud_world.size();
    cloud_world.height = 1;
    cloud_world.is_dense = false;

    sensor_msgs::PointCloud2 cloud_msg;
    pcl::toROSMsg(cloud_world, cloud_msg);
    cloud_msg.header.frame_id = world_frame;
    cloud_msg.header.stamp = stamp;

    cloud_pub.publish(cloud_msg);

    visualization_msgs::MarkerArray marker_array;

    visualization_msgs::Marker delete_all;
    delete_all.header.frame_id = world_frame;
    delete_all.header.stamp = stamp;
    delete_all.action = visualization_msgs::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);

    const int stride = std::max(1, marker_stride);
    int marker_id = 0;

    for (std::size_t i = 0; i < data.size(); i += stride)
    {
        const auto &item = data[i];

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(
            item.covariance_world);

        // SelfAdjointEigenSolver returns eigenvalues in ascending order.
        Eigen::Vector3d eigenvalues =
            solver.eigenvalues().cwiseMax(0.0);

        Eigen::Matrix3d eigenvectors =
            solver.eigenvectors();

        // A quaternion requires a proper rotation matrix.
        if (eigenvectors.determinant() < 0.0)
            eigenvectors.col(0) *= -1.0;

        Eigen::Quaterniond q(eigenvectors);
        q.normalize();

        Eigen::Vector3d diameter =
            2.0 * sigma_scale *
            eigenvalues.cwiseSqrt();

        diameter = diameter.cwiseMax(
            Eigen::Vector3d::Constant(minimum_axis_size));

        visualization_msgs::Marker marker;
        marker.header.frame_id = world_frame;
        marker.header.stamp = stamp;

        marker.ns = "point_covariances";
        marker.id = marker_id++;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;

        marker.pose.position.x = item.point_world.x();
        marker.pose.position.y = item.point_world.y();
        marker.pose.position.z = item.point_world.z();

        marker.pose.orientation.x = q.x();
        marker.pose.orientation.y = q.y();
        marker.pose.orientation.z = q.z();
        marker.pose.orientation.w = q.w();

        marker.scale.x = diameter.x();
        marker.scale.y = diameter.y();
        marker.scale.z = diameter.z();

        marker.color.r = 1.0f;
        marker.color.g = 0.15f;
        marker.color.b = 0.05f;
        marker.color.a = 0.35f;

        marker.lifetime = ros::Duration(0.0);

        marker_array.markers.push_back(marker);
    }

    covariance_pub.publish(marker_array);
}

void MAP_::check_body_cov(PointCloudXYZI::Ptr &cloud_sensor, ros::Publisher &cloud_pub, ros::Publisher &covariance_pub)
{
    if (covariance_pub.getNumSubscribers() > 0)
    {
        Sophus::SE3 T_world_sensor = Sophus::SE3(x_.rot, x_.pos) * Sophus::SE3(x_.offset_R_L_I, x_.offset_T_L_I);

        PointCovVector points_with_cov =
            transformCloudWithCovariances(
                *cloud_sensor,
                T_world_sensor,
                0.01,
                0.01);

        publishPointsAndCovariances(
            points_with_cov,
            "world",
            ros::Time::now(),
            cloud_pub,
            covariance_pub,
            5,
            45.0);
    }
}

std::tuple<cov, vectorized_state, int, double, cov> BuildSystem_MLS(const double &kernel, const state &x_, PointCloudXYZI::Ptr &src_frame,
                                                                    const VoxelHashMap &searchGrid, bool update_neighbours, const bool extrinsic_est,
                                                                    std::vector<PointState> &global_States, const int &k_n)
{
    if (src_frame->size() >= max_points)
    {
        throw std::runtime_error("Estimator error: points: " + std::to_string(src_frame->size()) +
                                 " > " + std::to_string(max_points) + " (Estimator.cpp - BuildSystem_MLS)");
    }

    // std::cout << "\nBuildSystem_MLS:" << std::endl;

    std::vector<cov> Hs_planar(NUM_THREADS, cov::Zero());
    std::vector<vectorized_state> bs_planar(NUM_THREADS, vectorized_state::Zero());
    std::vector<int> used_planar(NUM_THREADS, 0);
    std::vector<double> chi2_planar(NUM_THREADS, 0.0);

    std::vector<cov> B_planar(NUM_THREADS, cov::Zero());

    const int N = src_frame->size();
    double travelled_distance = x_.pos.norm();
    auto R = x_.rot.matrix();
    auto Rt = R.transpose();
#ifdef MP_EN
#pragma omp parallel for schedule(static) num_threads(NUM_THREADS)
#endif
    for (int i = 0; i < N; i++)
    {
        const auto &pt = src_frame->points[i];
        // Transform point
        V3D p_body(pt.x, pt.y, pt.z);
        V3D p_I = x_.offset_R_L_I * p_body + x_.offset_T_L_I;
        V3D p_W = x_.rot * p_I + x_.pos;

        // Nearest neighbors
        auto &points_near = global_States[i].neighbours;
        if (update_neighbours)
        {
            PointType point_world;
            point_world.x = p_W(0);
            point_world.y = p_W(1);
            point_world.z = p_W(2);
            // point_world.intensity = pt.intensity;

            searchGrid.GetClosestNeighbors_optimized(point_world, k_n, points_near, 1.0);

            // searchGrid.GetCLosestVoxel(point_world, points_near, k_n, 1); //just a test

            global_States[i].valid = points_near.size() == k_n;
        }

        if (!global_States[i].valid)
            continue;

        if (update_neighbours)
        {
#ifdef BUILD_WITH_TREES
            bool check_for_existing_normals = use_trees; // this one has some normals from cylinders
#else
            bool check_for_existing_normals = false; // nor normals here, just PCA
#endif
            // PCA plane estimation
            Eigen::Matrix<float, 4, 1> pabcd;
            double plane_var = 1.0;
            V3D q_ref;
            // compute PCA when neighbors update
            // std::cout<<"points_near:"<<points_near.size()<<", k_n:"<<k_n<<std::endl;
            // for(int l=0;l<points_near.size();l++)
            // {
            //     const auto &p = points_near[l];
            //     auto dist = (V3D(p.x, p.y, p.z) - p_W).norm();
            //     std::cout<<"l:"<<l<<" dist:"<<dist<<std::endl;
            // }
            if (ekf::esti_plane_pca(k_n, pabcd, points_near, planarity_threshold, plane_var, q_ref, check_for_existing_normals))
            {
                landmark l;
                l.norm = V3D(pabcd(0), pabcd(1), pabcd(2));
                l.d = pabcd(3);
                l.var = plane_var; // lambda0 + LASER_POINT_COV;  // Plane uncertainty from PCA + sensor
                l.q_ref = q_ref;

                if (use_body_cov)
                {
                    // LiDAR -> world rotation
                    const M3D R_WL = (x_.rot * x_.offset_R_L_I).matrix();
                    M3D point_cov_L = calcBodyVar(p_body, 0.01, 0.01); // body 3d var of a lidar point
                    // rotate covariance to world
                    const M3D point_cov_W = R_WL * point_cov_L * R_WL.transpose();
                    // Project point covariance onto the plane normal
                    const double point_plane_var = l.norm.dot(point_cov_W * l.norm);
                    l.var = plane_var + point_plane_var - LASER_POINT_COV; // this is how its supposed to be
                }

                // {
                //     l.pts_local.clear();
                //     l.pts_scan_id.clear();
                //     for(int f = 0;f<NUM_MATCH_POINTS;f++)
                //     {
                //         const auto &p = points_near[f];
                //         l.pts_local.push_back(V3D(p.x_i, p.y_i, p.z_i));
                //         l.pts_scan_id.push_back(p.scan_id);
                //     }
                // }

                global_States[i].lm = l;
                global_States[i].valid = true;
            }
            else
            {
                global_States[i].valid = false;
            }
        }

        if (global_States[i].valid)
        {
            const auto &l = global_States[i].lm;

            // Residual (point-to-plane)
            double r = l.norm.dot(p_W) + l.d; // might lose precision if d far from origin
            const double var = l.var;         // + model_variance;
            // double r = l.norm.dot(p_W - l.q_ref); //minus reference point q_ref before dotting keeps the values small
            double base_weight = (travelled_distance > 5.0) ? (1.0 / var) : (1.0 / LASER_POINT_COV);
            double norm_r = r / std::sqrt(var);
            double w = base_weight * huber(norm_r, kernel);

            // Jacobian
            V3D C = Rt * l.norm;
            M3D point_I_crossmat;
            point_I_crossmat << SKEW_SYM_MATRX(p_I);
            V3D A = point_I_crossmat * C;

            Jacobian_plane J = Jacobian_plane::Zero();
            J.block<1, 3>(0, P_ID) = l.norm.transpose(); // left-multiplied state
            J.block<1, 3>(0, R_ID) = A.transpose();      // right multiplied state

            // l.var = plane_var;  //lambda0 + LASER_POINT_COV;

            if (extrinsic_est)
            {
                M3D point_crossmat;
                point_crossmat << SKEW_SYM_MATRX(p_body);

                V3D B = point_crossmat * x_.offset_R_L_I.matrix().transpose() * C;

                J.block<1, 3>(0, Re_ID) = B.transpose();
                J.block<1, 3>(0, Te_ID) = C.transpose();
            }

            // Accumulate
            // cov B = b * b.transpose();
            cov B = J.transpose() * (w * w * r * r) * J;

            int tid = omp_get_thread_num();
            Hs_planar[tid].noalias() += J.transpose() * w * J;
            bs_planar[tid].noalias() += J.transpose() * w * (-r);

            chi2_planar[tid] += w * r * r;
            used_planar[tid]++;
            B_planar[tid] += B;
        }
    }

    // Reduce threads
    cov H_final = cov::Zero();
    vectorized_state b_final = vectorized_state::Zero();
    int used_final = 0;
    double chi2_final = 0.0;

    cov B_final = cov::Zero();

    for (int t = 0; t < NUM_THREADS; t++)
    {
        H_final += Hs_planar[t];
        b_final += bs_planar[t];
        used_final += used_planar[t];
        chi2_final += chi2_planar[t];

        B_final += B_planar[t];
    }

    return {H_final, b_final, std::max(used_final, 1), chi2_final, B_final};
}

std::tuple<cov, vectorized_state, int, double, cov>
BuildSystemFused_KDTree(const double &kernel, const state &x_, PointCloudXYZI::Ptr &src_frame,
                        const PointCloudXYZI::Ptr &map, const pcl::KdTreeFLANN<PointType>::Ptr &tree, bool update_neighbours, const bool extrinsic_est,
                        std::vector<PointState> &global_States, const int &k_n)
{
    if (src_frame->size() >= max_points)
    {
        throw std::runtime_error("Estimator error: points: " + std::to_string(src_frame->size()) +
                                 " > " + std::to_string(max_points) + " (Estimator.cpp - BuildSystem_KDTREE)");
    }

    std::vector<cov> Hs_planar(NUM_THREADS, cov::Zero());
    std::vector<vectorized_state> bs_planar(NUM_THREADS, vectorized_state::Zero());
    std::vector<int> used_planar(NUM_THREADS, 0);
    std::vector<double> chi2_planar(NUM_THREADS, 0.0);

    std::vector<cov> B_planar(NUM_THREADS, cov::Zero());

    const int N = src_frame->size();
    double travelled_distance = x_.pos.norm();
    auto R = x_.rot.matrix();
    auto Rt = R.transpose();
#ifdef MP_EN
#pragma omp parallel for schedule(static) num_threads(NUM_THREADS)
#endif
    for (int i = 0; i < N; i++)
    {
        const auto &pt = src_frame->points[i];

        // Transform point
        V3D p_body(pt.x, pt.y, pt.z);
        V3D p_I = x_.offset_R_L_I * p_body + x_.offset_T_L_I;
        V3D p_W = x_.rot * p_I + x_.pos;

        // Nearest neighbors
        auto &points_near = global_States[i].neighbours;
        if (update_neighbours)
        {
            PointType point_world;
            point_world.x = p_W(0);
            point_world.y = p_W(1);
            point_world.z = p_W(2);
            // point_world.intensity = pt.intensity;

            std::vector<int> pointSearchInd(k_n);
            std::vector<float> pointSearchSqDis(k_n);
            global_States[i].valid = false;
            if (tree->nearestKSearch(point_world, k_n, pointSearchInd, pointSearchSqDis) >= k_n)
            {
                global_States[i].valid = pointSearchSqDis[k_n - 1] <= 1.0;
                if (global_States[i].valid)
                {
                    points_near.clear();
                    for (int j = 0; j < pointSearchInd.size(); j++)
                    {
                        points_near.insert(points_near.begin(), map->points[pointSearchInd[j]]);
                    }
                }
            }
        }

        if (!global_States[i].valid)
            continue;

        if (update_neighbours)
        {
            // PCA plane estimation
            Eigen::Matrix<float, 4, 1> pabcd;
            double plane_var = 1.0;
            V3D q_ref;
            // compute PCA when neighbors update
            if (ekf::esti_plane_pca(k_n, pabcd, points_near, planarity_threshold, plane_var, q_ref))
            {
                landmark l;
                l.norm = V3D(pabcd(0), pabcd(1), pabcd(2));
                l.d = pabcd(3);
                l.var = plane_var;
                l.q_ref = q_ref;

                global_States[i].lm = l;
                global_States[i].valid = true;

                if (use_body_cov)
                {
                    // LiDAR -> world rotation
                    const M3D R_WL = (x_.rot * x_.offset_R_L_I).matrix();
                    M3D point_cov_L = calcBodyVar(p_body, 0.01, 0.01); // body 3d var of a lidar point
                    // rotate covariance to world
                    const M3D point_cov_W = R_WL * point_cov_L * R_WL.transpose();
                    // Project point covariance onto the plane normal
                    const double point_plane_var = l.norm.dot(point_cov_W * l.norm);
                    l.var = plane_var + point_plane_var - LASER_POINT_COV; // this is how its supposed to be
                }
            }
            else
            {
                global_States[i].valid = false;
            }
        }

        if (global_States[i].valid)
        {
            const auto &l = global_States[i].lm;

            // Residual (point-to-plane)
            double r = l.norm.dot(p_W) + l.d;

            const double var = l.var; // + model_variance;

            // double r = l.norm.dot(p_W - l.q_ref);
            double base_weight = (travelled_distance > 5.0) ? (1.0 / var) : (1.0 / LASER_POINT_COV);
            double norm_r = r / std::sqrt(var);
            double w = base_weight * huber(norm_r, kernel);

            // std::cout<<"\nr:"<<r<<", std:"<<std::sqrt(l.var)<<", norm_r:"<<norm_r<<", base_weight:"<<base_weight<<", kernel:"<<kernel<<std::endl;
            // double huber_1 = huber(norm_r, 1.0);
            // double huber_01 = huber(norm_r, 0.1);

            // std::cout<<"huber_1:"<<huber_1<<", huber_01:"<<huber_01<<std::endl;
            // double w_1 = base_weight * huber_1;
            // double w_01 = base_weight * huber_01;
            // std::cout<<"w_1:"<<w_1<<", w_01:"<<w_01<<std::endl;

            // Jacobian
            V3D C = Rt * l.norm;
            M3D point_I_crossmat;
            point_I_crossmat << SKEW_SYM_MATRX(p_I);
            V3D A = point_I_crossmat * C;

            Jacobian_plane J = Jacobian_plane::Zero();
            J.block<1, 3>(0, P_ID) = l.norm.transpose(); // right-multiplied state
            J.block<1, 3>(0, R_ID) = A.transpose();      // right multiplied state

            if (extrinsic_est)
            {
                M3D point_crossmat;
                point_crossmat << SKEW_SYM_MATRX(p_body);

                V3D B = point_crossmat * x_.offset_R_L_I.matrix().transpose() * C;

                J.block<1, 3>(0, Re_ID) = B.transpose();
                J.block<1, 3>(0, Te_ID) = C.transpose();
            }

            // Accumulate
            int tid = omp_get_thread_num();
            Hs_planar[tid].noalias() += J.transpose() * w * J;
            bs_planar[tid].noalias() += J.transpose() * w * (-r);
            chi2_planar[tid] += w * r * r;
            used_planar[tid]++;

            cov B = J.transpose() * (w * w * r * r) * J;
            B_planar[tid] += B;
        }
    }

    // Reduce threads
    cov H_final = cov::Zero();
    vectorized_state b_final = vectorized_state::Zero();
    int used_final = 0;
    double chi2_final = 0.0;

    cov B_final = cov::Zero();

    for (int t = 0; t < NUM_THREADS; t++)
    {
        H_final += Hs_planar[t];
        b_final += bs_planar[t];
        used_final += used_planar[t];
        chi2_final += chi2_planar[t];

        B_final += B_planar[t];
    }

    return {H_final, b_final, std::max(used_final, 1), chi2_final, B_final};
}

#define BUILD_WITH_TREES

#ifdef BUILD_WITH_TREES
std::tuple<cov, vectorized_state, int, double, cov> MAP_::BuildTreeCylinderSystem_openMP(
    const state &x, const std::vector<LandmarkCorrespondence> &da, const Sophus::SE3 &lidar_to_imu)
{
    std::vector<cov> Hs(NUM_THREADS, cov::Zero());
    std::vector<vectorized_state> bs(NUM_THREADS, vectorized_state::Zero());
    std::vector<int> points_used(NUM_THREADS, 0);
    std::vector<double> chi2_planar(NUM_THREADS, 0.0);
    std::vector<cov> B_planar(NUM_THREADS, cov::Zero());

    const M3D R = x.rot.matrix();
    const int num_clusters = static_cast<int>(da.size());

#ifdef MP_EN
// #pragma omp parallel for schedule(dynamic, 1) num_threads(NUM_THREADS)  //might not be deterministic
#pragma omp parallel for schedule(static) num_threads(NUM_THREADS) // deterministic
// #pragma omp parallel for
#endif
    for (int i = 0; i < num_clusters; i++)
    {
        const auto &cluster = da[i];
        const auto &cloud = cluster.src_cloud_points;
        const int thread_id = omp_get_thread_num();

        // Target geometric primitives for this cylinder
        const V3D axis = cluster.tgt.axis.normalized();
        const V3D &p0 = cluster.tgt.axis_point;
        const double &r = cluster.tgt.circle_radius; // radius
        const double meas_var = cluster.tgt.circle_variance + LASER_POINT_COV;

        const double sqrt_meas_var = std::sqrt(meas_var);
        const double base_weight = 1.0 / meas_var;

        cov H_cluster = cov::Zero();
        vectorized_state b_cluster = vectorized_state::Zero();
        cov B_cluster = cov::Zero();
        double chi_cluster = 0.0;
        int n_cluster = 0;

        for (const auto &pt_raw : cloud->points)
        {
            V3D p_imu = x.offset_R_L_I * V3D(pt_raw.x, pt_raw.y, pt_raw.z) + x.offset_T_L_I;
            V3D p = x.rot * p_imu + x.pos;
            V3D d = p - p0;

            // orthogonal distance to cylinder axis
            double proj = d.dot(axis);
            V3D d_perp = d - proj * axis;
            double dist = d_perp.norm();

            // edge cases,  point lies exactly on the axis
            if (dist < 1e-5)
                continue;

            double ri = dist - r;

            double norm_r = ri / sqrt_meas_var;

            double w = base_weight * huber(norm_r, robust_sigma);

            Jacobian_plane Ji = Jacobian_plane::Zero();
            bool analytical = true; // false;

            if (analytical)
            {
                V3D n_hat = d_perp / dist;
                Ji.block<1, 3>(0, P_ID) = n_hat.transpose();
                Ji.block<1, 3>(0, R_ID) = -n_hat.transpose() * R * Sophus::SO3::hat(p_imu);
            }
            else
            {
                // Numerical Jacobian
                constexpr double eps = 1e-6;
                for (int k = 0; k < 6; ++k)
                {
                    vectorized_state dx_num = vectorized_state::Zero();
                    dx_num(k) = eps;
                    state x_perturbed = boxplus(x, dx_num);

                    Sophus::SE3 T_perturbed = Sophus::SE3(x_perturbed.rot, x_perturbed.pos) * lidar_to_imu;
                    V3D p_pert = T_perturbed * V3D(pt_raw.x, pt_raw.y, pt_raw.z);
                    V3D d_pert = p_pert - p0;
                    double proj_pert = d_pert.dot(axis);
                    V3D d_perp_pert = d_pert - proj_pert * axis;

                    Ji(0, k) = ((d_perp_pert.norm() - r) - ri) / eps;
                }
            }

            // Hs[thread_id].noalias() += Ji.transpose() * w * Ji;
            // bs[thread_id].noalias() += Ji.transpose() * w * (-ri);
            // points_used[thread_id]++;
            // chi2_planar[thread_id] += w * ri * ri;

            H_cluster.noalias() += Ji.transpose() * w * Ji;
            b_cluster.noalias() += Ji.transpose() * w * (-ri);
            chi_cluster += w * ri * ri;
            ++n_cluster;

            B_cluster.noalias() += Ji.transpose() * (w * w * ri * ri) * Ji;
        }

        // average hessian and gradient per cylinder/cluster - otherwise they are not independent
        if (n_cluster > 0)
        {
            double scale = 1.0 / static_cast<double>(n_cluster);

            Hs[thread_id] += scale * H_cluster;
            bs[thread_id] += scale * (b_cluster);
            chi2_planar[thread_id] += scale * chi_cluster;
            points_used[thread_id]++;

            B_planar[thread_id] += scale * B_cluster;
        }
    }

    // thread reduction
    for (int i = 1; i < NUM_THREADS; i++)
    {
        Hs[0] += Hs[i];
        bs[0] += bs[i];
        points_used[0] += points_used[i];
        chi2_planar[0] += chi2_planar[i];

        B_planar[0] += B_planar[i];
    }

    int total_points = std::max(points_used[0], 1);   // here total_points will be number of cylinders -  similar to the number of planes 
    return {Hs[0], bs[0], total_points, chi2_planar[0], B_planar[0]};
}

#endif

std::tuple<cov, vectorized_state, int, double, cov> BuildSystemDual_MLS(const double &kernel, const state &x_, PointCloudXYZI::Ptr &src_frame,
                                                                        const VoxelHashMap &searchGrid, bool update_neighbours, const bool extrinsic_est,
                                                                        std::vector<PointState> &global_States, std::vector<PointState> &Dual_global_States, const int &k_n)
{
    if (src_frame->size() >= max_points)
    {
        throw std::runtime_error("Estimator error: points: " + std::to_string(src_frame->size()) +
                                 " > " + std::to_string(max_points) + " (Estimator.cpp - BuildSystemDual_MLS)");
    }

    std::vector<cov> Hs_planar(NUM_THREADS, cov::Zero());
    std::vector<vectorized_state> bs_planar(NUM_THREADS, vectorized_state::Zero());
    std::vector<int> used_planar(NUM_THREADS, 0);
    std::vector<double> chi2_planar(NUM_THREADS, 0.0);

    std::vector<cov> B_planar(NUM_THREADS, cov::Zero());

    const int N = src_frame->size();
    double travelled_distance = x_.pos.norm();
    auto R = x_.rot.matrix();
    auto Rt = R.transpose();

    const M3D R_W_I = x_.rot.matrix();
    const M3D R_I_W = R_W_I.transpose();
    const M3D R_I_L = x_.offset_R_L_I.matrix();
    const M3D R_L_I = R_I_L.transpose();

#ifdef MP_EN
#pragma omp parallel for schedule(static) num_threads(NUM_THREADS)
#endif
    for (int i = 0; i < N; i++)
    {
        const auto &pt = src_frame->points[i];
        // Transform point
        V3D p_body(pt.x, pt.y, pt.z);
        V3D p_I = x_.offset_R_L_I * p_body + x_.offset_T_L_I;
        V3D p_W = x_.rot * p_I + x_.pos;

        // Nearest neighbors
        auto &points_near = global_States[i].neighbours;
        // search NN neighbours
        if (update_neighbours)
        {
            PointType point_world;
            point_world.x = p_W(0);
            point_world.y = p_W(1);
            point_world.z = p_W(2);
            // point_world.intensity = pt.intensity;

            searchGrid.GetClosestNeighbors_optimized(point_world, k_n, points_near, 1.0);

            global_States[i].valid = points_near.size() == k_n;
        }

        if (!global_States[i].valid)
            continue;

        // fit planarity
        if (update_neighbours)
        {
            // PCA plane estimation
            Eigen::Matrix<float, 4, 1> pabcd;
            double plane_var = 1.0;
            V3D q_ref;
            if (ekf::esti_plane_pca(k_n, pabcd, points_near, planarity_threshold, plane_var, q_ref, false))
            {
                landmark l;
                l.norm = V3D(pabcd(0), pabcd(1), pabcd(2));
                l.d = pabcd(3);
                l.var = plane_var;
                l.q_ref = q_ref;
                global_States[i].lm = l;
                global_States[i].valid = true;

                if (use_body_cov)
                {
                    // LiDAR -> world rotation
                    const M3D R_WL = (x_.rot * x_.offset_R_L_I).matrix();
                    M3D point_cov_L = calcBodyVar(p_body, 0.01, 0.01); // body 3d var of a lidar point
                    // rotate covariance to world
                    const M3D point_cov_W = R_WL * point_cov_L * R_WL.transpose();
                    // Project point covariance onto the plane normal
                    const double point_plane_var = l.norm.dot(point_cov_W * l.norm);
                    l.var = plane_var + point_plane_var - LASER_POINT_COV; // this is how its supposed to be
                }
            }
            else
            {
                global_States[i].valid = false;
            }
        }

        // compute residuals and jacobians
        if (global_States[i].valid)
        {
            const auto &l = global_States[i].lm;

            // Residual (point-to-plane)
            double r = l.norm.dot(p_W) + l.d; // might lose precision if d far from origin
            const double var = l.var;         // + model_variance;
            // double r = l.norm.dot(p_W - l.q_ref); //minus reference point q_ref before dotting keeps the values small
            double base_weight = (travelled_distance > 5.0) ? (1.0 / var) : (1.0 / LASER_POINT_COV);
            double norm_r = r / std::sqrt(var);
            double w = base_weight * huber(norm_r, kernel);

            // Jacobian
            V3D C = Rt * l.norm;
            M3D point_I_crossmat;
            point_I_crossmat << SKEW_SYM_MATRX(p_I);
            V3D A = point_I_crossmat * C;

            Jacobian_plane J = Jacobian_plane::Zero();
            J.block<1, 3>(0, P_ID) = l.norm.transpose(); 
            J.block<1, 3>(0, R_ID) = A.transpose();      

            if (extrinsic_est)
            {
                M3D point_crossmat;
                point_crossmat << SKEW_SYM_MATRX(p_body);

                V3D B = point_crossmat * x_.offset_R_L_I.matrix().transpose() * C;

                J.block<1, 3>(0, Re_ID) = B.transpose();
                J.block<1, 3>(0, Te_ID) = C.transpose();
            }

            // Accumulate
            cov B = J.transpose() * (w * w * r * r) * J;

#ifdef MP_EN
            const int tid = omp_get_thread_num();
#else
            const int tid = 0;
#endif
            Hs_planar[tid].noalias() += J.transpose() * w * J;
            bs_planar[tid].noalias() += J.transpose() * w * (-r);
            chi2_planar[tid] += w * r * r;
            used_planar[tid]++;

            B_planar[tid] += B;
        }

        // for dual------------------------------------------------------
        if (global_States[i].valid)
        {
            const V3D &q_W = global_States[i].lm.q_ref;

            // transform q to local lidar frame
            const V3D q_I = R_I_W * (q_W - x_.pos);
            const V3D q_L = R_L_I * (q_I - x_.offset_T_L_I);

            auto &dual_points_near = Dual_global_States[i].neighbours;
            if (update_neighbours)
            {
                PointType query;
                query.x = static_cast<float>(q_L.x());
                query.y = static_cast<float>(q_L.y());
                query.z = static_cast<float>(q_L.z());

                searchGrid.GetDualClosestNeighbors_(query, k_n, dual_points_near, 1.0, 0.1);
                Dual_global_States[i].valid = dual_points_near.size() == k_n;

                // check if different rings
                if (!Dual_global_States[i].valid)
                    continue;

                const uint16_t first_ring = dual_points_near.front().ring;
                bool all_same_ring = true;
                for (std::size_t u = 1; u < dual_points_near.size(); ++u)
                {
                    if (dual_points_near[u].ring != first_ring)
                    {
                        all_same_ring = false; // found a different ring
                        break;
                    }
                }

                if (all_same_ring)
                {
                    // std::cout << "All neighbours belong to ring: "<< first_ring << '\n';
                    Dual_global_States[i].valid = false;
                    continue;
                }
            }

            if (!Dual_global_States[i].valid)
                continue;

            // fit planarity
            if (update_neighbours)
            {
                // PCA plane estimation
                Eigen::Matrix<float, 4, 1> pabcd;
                double plane_var = 1.0;
                V3D source_plane_reference;
                if (ekf::esti_plane_pca(k_n, pabcd, dual_points_near, planarity_threshold, plane_var, source_plane_reference, false))
                {
                    landmark l;
                    l.norm = V3D(pabcd(0), pabcd(1), pabcd(2));
                    l.d = pabcd(3);
                    l.var = std::max(plane_var, 1e-12);
                    l.q_ref = source_plane_reference;
                    Dual_global_States[i].lm = l;
                    Dual_global_States[i].valid = true;

                    // to be tested
                    if (use_body_cov)
                    {
                        M3D point_cov_L = calcBodyVar(source_plane_reference, 0.01, 0.01); // body 3d var of a lidar point
                        // Project point covariance onto the plane normal
                        const double point_plane_var = l.norm.dot(point_cov_L * l.norm);
                        l.var = plane_var + point_plane_var - LASER_POINT_COV; // this is how its supposed to be
                    }
                }
                else
                {
                    Dual_global_States[i].valid = false;
                }
            }

            // compute residuals and jacobians
            if (Dual_global_States[i].valid)
            {
                const auto &l = Dual_global_States[i].lm;
                const double r = l.norm.dot(q_L) + l.d;
                const double base_weight = 1.0 / l.var;
                const double normalized_r = r / std::sqrt(l.var);
                const double w = base_weight * huber(normalized_r, kernel);

                const V3D n_I = R_I_L * l.norm;
                const V3D n_W = R_W_I * n_I;

                Jacobian_plane J = Jacobian_plane::Zero();

                J.block<1, 3>(0, P_ID) = -n_W.transpose();
                J.block<1, 3>(0, R_ID) = -(q_I.cross(n_I)).transpose();

                // if (extrinsic_est)
                // {
                //     J.block<1, 3>(0, Re_ID) = -(q_L.cross(l.norm)).transpose();
                //     J.block<1, 3>(0, Te_ID) = -n_I.transpose();
                // }
#ifdef MP_EN
                const int tid = omp_get_thread_num();
#else
                const int tid = 0;
#endif

                Hs_planar[tid].noalias() += J.transpose() * w * J;
                bs_planar[tid].noalias() += J.transpose() * (w * -r);
                chi2_planar[tid] += w * r * r;
                used_planar[tid]++;

                // Accumulate
                cov B = J.transpose() * (w * w * r * r) * J;
                B_planar[tid] += B;
            }
        }
    }

    // Reduce threads
    cov H_final = cov::Zero();
    vectorized_state b_final = vectorized_state::Zero();
    int used_final = 0;
    double chi2_final = 0.0;

    cov B_final = cov::Zero();

    for (int t = 0; t < NUM_THREADS; t++)
    {
        H_final += Hs_planar[t];
        b_final += bs_planar[t];
        used_final += used_planar[t];
        chi2_final += chi2_planar[t];

        B_final += B_planar[t];
    }

    return {H_final, b_final, std::max(used_final, 1), chi2_final, B_final};
}

//----------------------------------------------------------------------------------------------
// to be tested - same no significant differences
int MAP_::test_lm(int maximum_iter, bool extrinsic_est, PointCloudXYZI::Ptr &feats_down_body, VoxelHashMap &searchGrid)
{
    /*    std::cout << "\n\ntest_lm\n"
              << std::endl;

    state x = x_;
    const state x_prop = x_;

    Eigen::LDLT<cov> prior_ldlt(P_);

    if (prior_ldlt.info() != Eigen::Success)
    {
        std::cerr << "LM: prior covariance decomposition failed\n";
        return 0;
    }

    cov Pinv = prior_ldlt.solve(cov::Identity());
    Pinv = 0.5 * (Pinv + Pinv.transpose());

    // LM parameters.
    double lambda = 1e-3;
    constexpr double lambda_min = 1e-12;
    constexpr double lambda_max = 1e12;
    constexpr int max_inner_iterations = 10;
    constexpr int required_converged_iterations = 2;

    int accepted_iterations = 0;
    int consecutive_converged = 0;
    bool any_step_accepted = false;

    for (int iter = 0; iter < maximum_iter; ++iter)
    {
        const auto &[JTJ_data_raw, JTr_data, num_points, chi2_data] =
            BuildSystem_MLS(
                robust_sigma,
                x,
                feats_down_body,
                searchGrid,
                true,
                extrinsic_est,
                MLS_States,
                NUM_MATCH_POINTS);

        if (num_points <= 0 || !std::isfinite(chi2_data))
        {
            std::cerr << "LM: no valid planar correspondences\n";
            break;
        }

        const double fitness =
            chi2_data / static_cast<double>(num_points);

        std::cout << "\nLM iteration " << iter
                  << ", planar points: " << num_points
                  << "/" << feats_down_body->size()
                  << ", chi2: " << chi2_data
                  << ", fitness: " << fitness
                  << ", lambda: " << lambda
                  << std::endl;

        // Prior residual and Jacobian.
        const vectorized_state e = boxminus(x, x_prop);

        cov Jp = cov::Identity();
        Jp.block<3, 3>(R_ID, R_ID) =
            Jr_inv(e.block<3, 1>(R_ID, 0));

        // Undamped MAP normal equations.
        cov Lambda =
            JTJ_data_raw +
            Jp.transpose() * Pinv * Jp;

        Lambda = 0.5 * (Lambda + Lambda.transpose());

        const vectorized_state g =
            JTr_data -
            Jp.transpose() * Pinv * e;

        if (!Lambda.allFinite() || !g.allFinite())
        {
            std::cerr << "LM: non-finite normal equations\n";
            break;
        }

        const double prior_cost = e.dot(Pinv * e);
        const double cost_current =
            0.5 * (chi2_data + prior_cost);

        const vectorized_state D =
            Lambda.diagonal().cwiseMax(1e-12);

        bool step_accepted = false;
        vectorized_state accepted_dx =
            vectorized_state::Zero();

        for (int inner = 0; inner < max_inner_iterations; ++inner)
        {
            cov Lambda_damped = Lambda;

            Lambda_damped.diagonal().array() +=
                lambda * D.array();

            Eigen::LDLT<cov> ldlt(Lambda_damped);

            if (ldlt.info() != Eigen::Success)
            {
                lambda = std::min(10.0 * lambda, lambda_max);
                continue;
            }

            const vectorized_state dx = ldlt.solve(g);

            if (ldlt.info() != Eigen::Success || !dx.allFinite())
            {
                lambda = std::min(10.0 * lambda, lambda_max);
                continue;
            }

            const state x_candidate = boxplus(x, dx);


            const auto &[JTJ_candidate,
                         JTr_candidate,
                         num_candidate_points,
                         chi2_candidate] =
                BuildSystem_MLS(
                    robust_sigma,
                    x_candidate,
                    feats_down_body,
                    searchGrid,
                    false,
                    extrinsic_est,
                    MLS_States,
                    NUM_MATCH_POINTS);

            if (num_candidate_points <= 0 ||
                !std::isfinite(chi2_candidate))
            {
                lambda = std::min(10.0 * lambda, lambda_max);
                continue;
            }

            const vectorized_state e_candidate =
                boxminus(x_candidate, x_prop);

            const double prior_cost_candidate =
                e_candidate.dot(Pinv * e_candidate);

            const double cost_candidate =
                0.5 * (chi2_candidate + prior_cost_candidate);

            // Predicted decrease from the undamped quadratic model.
            const double predicted_reduction =
                g.dot(dx) -
                0.5 * dx.dot(Lambda * dx);

            const double actual_reduction =
                cost_current - cost_candidate;

            const double rho =
                predicted_reduction > 1e-12
                    ? actual_reduction / predicted_reduction
                    : -1.0;

            std::cout << "  inner: " << inner
                      << ", cost: " << cost_current
                      << " -> " << cost_candidate
                      << ", actual: " << actual_reduction
                      << ", predicted: " << predicted_reduction
                      << ", rho: " << rho
                      << ", |dx|: " << dx.norm()
                      << std::endl;

            if (std::isfinite(rho) && rho > 0.0)
            {
                x = x_candidate;
                accepted_dx = dx;

                step_accepted = true;
                any_step_accepted = true;
                ++accepted_iterations;

                if (rho > 0.75)
                    lambda *= 0.5;
                else if (rho < 0.25)
                    lambda *= 2.0;

                lambda = std::clamp(
                    lambda, lambda_min, lambda_max);

                break;
            }

            lambda = std::min(2.0 * lambda, lambda_max);

            if (lambda >= lambda_max)
                break;
        }

        if (!step_accepted)
        {
            std::cout << "LM: no acceptable step found\n";
            break;
        }

        // Require convergence on consecutive accepted iterations.
        const bool converged =
            accepted_dx.cwiseAbs().maxCoeff() <
            ESTIMATION_THRESHOLD_;

        if (converged)
            ++consecutive_converged;
        else
            consecutive_converged = 0;

        if (consecutive_converged >=
            required_converged_iterations)
        {
            std::cout << "LM converged after "
                      << accepted_iterations
                      << " accepted iterations\n";
            break;
        }
    }

    if (!any_step_accepted)
    {
        std::cout << "LM: state was not updated\n";
        return 0;
    }

    x_ = x;

    const auto &[JTJ_final_raw,
                 JTr_final,
                 num_final_points,
                 chi2_final] =
        BuildSystem_MLS(
            robust_sigma,
            x_,
            feats_down_body,
            searchGrid,
            true,
            extrinsic_est,
            MLS_States,
            NUM_MATCH_POINTS);

    if (num_final_points > 0 &&
        JTJ_final_raw.allFinite())
    {
        const vectorized_state e_final =
            boxminus(x_, x_prop);

        cov Jp_final = cov::Identity();
        Jp_final.block<3, 3>(R_ID, R_ID) =
            Jr_inv(e_final.block<3, 1>(R_ID, 0));

        cov Lambda_final =
            JTJ_final_raw +
            Jp_final.transpose() * Pinv * Jp_final;

        Lambda_final =
            0.5 * (Lambda_final + Lambda_final.transpose());

        Eigen::LDLT<cov> final_ldlt(Lambda_final);

        if (final_ldlt.info() == Eigen::Success)
        {
            cov P_candidate =
                final_ldlt.solve(cov::Identity());

            if (P_candidate.allFinite())
            {
                P_ = 0.5 *
                     (P_candidate + P_candidate.transpose());
            }
            else
            {
                std::cerr
                    << "LM: final covariance is non-finite; "
                    << "keeping previous covariance\n";
            }
        }
        else
        {
            std::cerr
                << "LM: final information matrix decomposition "
                << "failed; keeping previous covariance\n";
        }
    }
    else
    {
        std::cerr
            << "LM: final system is invalid; "
            << "keeping previous covariance\n";
    }

    std::cout << "LM update completed with "
              << accepted_iterations
              << "/" << maximum_iter
              << " accepted iterations, final chi2: "
              << chi2_final
              << ", final planar points: "
              << num_final_points
              << std::endl;

    return accepted_iterations;*/
    return 0;
}
//----------------------------------------------------------

#define dual_icp

// int h = 0;
int MAP_::update(PointCloudXYZI::Ptr &full_cloud, int maximum_iter, bool extrinsic_est, PointCloudXYZI::Ptr &feats_down_body, VoxelHashMap &searchGrid, TreeDetector *treeDetector,
                 const bool use_als, const PointCloudXYZI::Ptr &als_map, const pcl::KdTreeFLANN<PointType>::Ptr &als_tree,   // prior ALS map
                 const bool use_se3, const Sophus::SE3 &gnss_se3, const V3D &se3_std_pos_m, const V3D &se3_std_rot_deg,      // absolute SE3 meas,
                 bool use_se3_rel, const Sophus::SE3 &se3_rel, const V3D &se3_rel_std_pos_m, const V3D &se3_rel_std_rot_deg, // relative SE3 meas,
                 const Sophus::SE3 &prev_X,
                 const bool use_lc, const PointCloudXYZI::Ptr &lc_map, const pcl::KdTreeFLANN<PointType>::Ptr &lc_tree)
{
    // h++;
    // if(h%5 != 0)
    // {
    //     return 0;
    // }

#ifdef dual_icp
    // in the paper the results done with searchGrid.populateSrcGrid(full_cloud, 0.5); // for DUAL-stuff
    searchGrid.populateSrcGrid(full_cloud, 0.1); // to be tested - 0.1m is the default for dual-icp
#endif

    // if(use_se3)
    // {
    //     //some debug here - remove me later
    //     std::cout<<"gnss_se3:\n:"<<gnss_se3.matrix()<<std::endl;
    //     std::cout<<"se3_std_pos_m:"<<se3_std_pos_m.transpose()<<std::endl;
    //     std::cout<<"se3_std_rot_deg:"<<se3_std_rot_deg.transpose()<<std::endl;
    // }

    obj_struct status;
    status.valid = true;
    status.converge = true;

    int converged_times = 0;

    state x = x_;            // Current estimate
    state x_prop = x_;       // Prior mean
    cov P_prop = P_;         // Prior covariance
    cov Pinv = P_.inverse(); // 24x24
    // prior Jacobian J_p
    cov Jp = cov::Identity();

    int iteration_finished = 0;

#ifdef BUILD_WITH_TREES
    std::vector<LandmarkCorrespondence> da;
    Sophus::SE3 lidar_to_imu = Sophus::SE3(x.offset_R_L_I, x.offset_T_L_I);
    if (treeDetector != nullptr)
    {
        Sophus::SE3 best_guess_ = Sophus::SE3(x.rot, x.pos) * lidar_to_imu;
        da = treeDetector->findCorrespondences(best_guess_, 0.25, 0.01);
        std::cout << "Estimator update found " << da.size() << " cylinder correspondences" << std::endl;
    }

#endif

    for (int iter = 0; iter < maximum_iter; ++iter)
    {
        iteration_finished = iter;

        cov JTJ = cov::Zero();
        vectorized_state JTr = vectorized_state::Zero();
        cov B = cov::Zero();

        double l = 1, weighted_squared_error = 0.;
        int residual_count = 0;

#ifdef BUILD_WITH_TREES
        double added_cyl = 0;
        if (use_trees && da.size() > 1)
        {
            const auto &[JTJ_cyl, JTr_cyl, n_cyl, chi_cyl, B_cyl] = BuildTreeCylinderSystem_openMP(x, da, lidar_to_imu);
            JTJ += JTJ_cyl;
            JTr += JTr_cyl;
            B += B_cyl;
            std::cout << "MLS register with " << n_cyl << " cylinder points, chi_cyl:" << chi_cyl << std::endl;

            added_cyl = n_cyl;

            residual_count += n_cyl;

        //In the paper the cylinder and plane residual are summed up,
        //here  the cylinders are separate for a quick test 
        }
#endif
        if (use_als)
        {
#ifdef dual_icp
            const auto &[JTJ_mls, JTr_mls, da_mls, chi2_mls, B_mls] = BuildSystemDual_MLS(robust_sigma, x, feats_down_body, searchGrid, status.converge, extrinsic_est, MLS_States, Dual_MLS_States, NUM_MATCH_POINTS);

#else
            const auto &[JTJ_mls, JTr_mls, da_mls, chi2_mls, B_mls] = BuildSystem_MLS(robust_sigma, x, feats_down_body, searchGrid, status.converge, extrinsic_est, MLS_States, NUM_MATCH_POINTS);
#endif
            const auto &[JTJ_als, JTr_als, da_als, chi2_als, B_als] = BuildSystemFused_KDTree(3. * robust_sigma, x, feats_down_body, als_map, als_tree, status.converge, extrinsic_est, ALS_States, NUM_MATCH_POINTS);
            // const auto &[JTJ_als, JTr_als, da_als, chi2_als ] = BuildSystemFused_KDTree(robust_sigma, x, feats_down_body, als_map, als_tree, status.converge, extrinsic_est, ALS_States, NUM_MATCH_POINTS);

            l = std::max(static_cast<double>(da_mls), static_cast<double>(da_als));

            double alpha = std::max(l / static_cast<double>(da_mls), 1.0);
            JTJ += alpha * JTJ_mls;
            JTr += alpha * JTr_mls;
            B += alpha * B_mls;
            // WARNING CHECK FOR ALS
            if (da_als < 3)
            {
                std::cerr << "\033[33m" << "[WARNING] Cannot find the ALS: " << da_als << " valid points" << "\033[0m \n"
                          << std::endl;
            }
            else
            {
                alpha = std::max(l / static_cast<double>(da_als), 1.0);
                JTJ += alpha * JTJ_als;
                JTr += alpha * JTr_als;
                B += alpha * B_als;
            }
            std::cout << "MLS register with " << da_mls << "/" << feats_down_body->size() << " planar points, chi2:" << chi2_mls << " fitness:" << chi2_mls / da_mls << std::endl;
            std::cout << "ALS register with " << da_als << "/" << feats_down_body->size() << " planar points, alpha:" << alpha << ", chi2:" << chi2_als << " fitness:" << chi2_als / da_als << std::endl;

            residual_count += da_als;
            residual_count += da_mls;

            weighted_squared_error += chi2_mls;
            weighted_squared_error += chi2_als;
        }
        else
        {
#ifdef dual_icp
            const auto &[JTJ_mls, JTr_mls, da_mls, chi2_mls, B_mls] = BuildSystemDual_MLS(robust_sigma, x, feats_down_body, searchGrid, status.converge, extrinsic_est, MLS_States, Dual_MLS_States, NUM_MATCH_POINTS);
#else
            const auto &[JTJ_mls, JTr_mls, da_mls, chi2_mls, B_mls] = BuildSystem_MLS(robust_sigma, x, feats_down_body, searchGrid, status.converge, extrinsic_est, MLS_States, NUM_MATCH_POINTS);
#endif

            l = std::max(da_mls, 1);

            JTJ += JTJ_mls;
            JTr += JTr_mls;

            std::cout << "\nMLS register with " << da_mls << "/" << feats_down_body->size() << " planar points, chi2:" << chi2_mls << " fitness:" << chi2_mls / da_mls << std::endl;
            residual_count += da_mls;
            weighted_squared_error += chi2_mls;

            B += B_mls;
        }

        if (use_lc) //this was not used in the paper  -  to be tested 
        {
            const auto &[JTJ_lc, JTr_lc, da_lc, chi2_lc, B_lc] = BuildSystemFused_KDTree(robust_sigma, x, feats_down_body, lc_map, lc_tree, status.converge, extrinsic_est, LC_States, NUM_MATCH_POINTS);
            if (da_lc < 3)
            {
                std::cerr << "\033[33m" << "[WARNING] Cannot find the LC: " << da_lc << " valid points" << "\033[0m \n"
                          << std::endl;
            }
            else
            {
                double alpha = std::max(l / static_cast<double>(da_lc), 1.0);
                std::cout << "LC filter register with " << da_lc << "/" << feats_down_body->size() << " planar points, alpha:" << alpha << ", chi2_lc:" << chi2_lc << " fitness:" << chi2_lc / da_lc << std::endl;
                JTJ += alpha * JTJ_lc;
                JTr += alpha * JTr_lc;
                residual_count += da_lc;
                weighted_squared_error += chi2_lc;

                B += alpha * B_lc;
            }
        }

        if (use_se3) //not used in the paper 
        {
            const Sophus::SE3 &predicted_absolute_se3 = Sophus::SE3(x.rot, x.pos);
            const auto &[JTJ_se3, JTr_se3] = BuildLinearSystem_SE3(predicted_absolute_se3, gnss_se3, se3_std_pos_m, se3_std_rot_deg);
            JTJ += l * JTJ_se3;
            JTr += l * JTr_se3;
            residual_count += 1;
            std::cout << "SE3 register with scalling:" << l << std::endl;
        }

        if (use_se3_rel) //not used in the paper 
        {
            const Sophus::SE3 &predicted_relative_se3 = prev_X.inverse() * Sophus::SE3(x_.rot, x_.pos);
            const auto &[JTJ_se3, JTr_se3] = BuildLinearSystem_SE3(predicted_relative_se3, gnss_se3, se3_std_pos_m, se3_std_rot_deg);
            JTJ += l * JTJ_se3;
            JTr += l * JTr_se3;
            residual_count += 1;
        }

        // PRIOR RESIDUAL
        vectorized_state e = boxminus(x, x_prop);

        V3D phi = e.block<3, 1>(R_ID, 0);

        cov Lambda;
        vectorized_state g;

        Jp.block<3, 3>(R_ID, R_ID) = Jr_inv(phi);

        // MAP NORMAL EQUATIONS
        Lambda = JTJ + Jp.transpose() * Pinv * Jp;
        g = JTr - Jp.transpose() * Pinv * e;

        vectorized_state dx = Lambda.ldlt().solve(g);
        // print_dx(dx);

        // Update state
        x = boxplus(x, dx);

        // CONVERGENCE CHECK
        status.converge = true;
        for (int j = 0; j < state_size; ++j)
        {
            if (std::fabs(dx[j]) > ESTIMATION_THRESHOLD_)
            {
                status.converge = false;
                break;
            }
        }

        if (status.converge)
        {
            converged_times++;
        }

        if (converged_times > 1 || iter == maximum_iter - 1)
        {
            e = boxminus(x, x_prop);

            phi = e.block<3, 1>(R_ID, 0);

            Jp.block<3, 3>(R_ID, R_ID) = Jr_inv(phi);

            // Final posterior covariance
            cov Lambda_final = JTJ + Jp.transpose() * Pinv * Jp;

            // Matrix6d H_block = Lambda_final.block<6, 6>(0, 0);
            // if (Hessian_Degeneracy("Lambda_final", H_block, true))
            // {
            //     Lambda_final.block<6, 6>(0, 0) = H_block;
            //     std::cerr << "[WARN] Lambda_final 6x6 block was degenerate and was regularized." << std::endl;
            //     std::cout << "very bad data,  press enter to continue ..." << std::endl;
            //     std::cin.get();
            // }

            P_ = Lambda_final.inverse(); // traditional

            // taking prior into account for B - THIS WAS NOT TESTED IN THE PAPER  - RESULTS WERE NOT ADDED
            //cov covariance = P_ * (B + Jp.transpose() * Pinv * Jp) * P_.transpose();
            //P_ = covariance;

            // }

            // to be tested - check for time and accuracy
            //  Eigen::LDLT<cov> ldlt(Lambda_final);
            //  P_ = ldlt.solve(cov::Identity());

            x_ = x;

            break;
        }
    }

    std::cout << "update in " << iteration_finished << "/" << maximum_iter << " iterations, converged_times: " << converged_times << std::endl;

    return iteration_finished;
}

//--------------------------------------------------------------------------------------
#ifdef try_octree
/*std::tuple<cov, vectorized_state, int, double> BuildSystem_(state &s, MAP_ &kf, PointCloudXYZI::Ptr &feats_down_body,
                                                            std::vector<M3D> var_down_body, std::unordered_map<VOXEL_LOC, OctoTree *> &voxel_map)
{
    std::vector<cov> Hs_planar(NUM_THREADS, cov::Zero());
    std::vector<vectorized_state> bs_planar(NUM_THREADS, vectorized_state::Zero());
    std::vector<int> used_planar(NUM_THREADS, 0);
    std::vector<double> chi2_planar(NUM_THREADS, 0.0);

    std::vector<pointWithCov> pv_list;
    PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI);
    transformLidar(s, feats_down_body, world_lidar);
    pv_list.resize(feats_down_body->size());

    for (size_t i = 0; i < feats_down_body->size(); i++)
    {
        pointWithCov pv;
        pv.point << feats_down_body->points[i].x, feats_down_body->points[i].y, feats_down_body->points[i].z;
        pv.point_world << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
        M3D cov_lidar = var_down_body[i];

        M3D cov_world = transformLiDARCovToWorld(pv.point, s, kf, cov_lidar);
        pv.cov = cov_world;
        pv.cov_lidar = cov_lidar;
        pv_list[i] = pv;
    }

    // ===============================================================================================================

    std::vector<ptpl> ptpl_list;
    std::vector<V3D> non_match_list;
    BuildResidualListOMP(voxel_map, max_voxel_size, 3.0, max_layer, pv_list,
                         ptpl_list, non_match_list);

    /// Computation of Measuremnt Jacobian matrix H and measurents vector
    int effct_feat_num = ptpl_list.size();
    if (effct_feat_num < 1)
    {
        ROS_WARN("No Effective Points! \n");
    }

#ifdef MP_EN
    omp_set_num_threads(NUM_THREADS);
#pragma omp parallel for
#endif
    for (int i = 0; i < effct_feat_num; i++)
    {
        V3D point_this_be(ptpl_list[i].point);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);

        V3D norm_vec(ptpl_list[i].normal);

        // calculate the Measuremnt Jacobian matrix H/
        V3D C(s.rot.matrix().transpose() * norm_vec);
        V3D A(point_crossmat * C);

        Jacobian_plane J = Jacobian_plane::Zero();
        J.block<1, 3>(0, P_ID) = norm_vec.transpose(); // right-multiplied state
        J.block<1, 3>(0, R_ID) = A.transpose();        // right multiplied state

        auto r = norm_vec.x() * ptpl_list[i].point_world.x() + norm_vec.y() * ptpl_list[i].point_world.y() + norm_vec.z() * ptpl_list[i].point_world.z() + ptpl_list[i].d;

        V3D point_world = ptpl_list[i].point_world;
        //  get the normal vector of closest surface/corner
        Eigen::Matrix<double, 1, 6> J_nq;
        J_nq.block<1, 3>(0, 0) = point_world - ptpl_list[i].center;
        J_nq.block<1, 3>(0, 3) = -ptpl_list[i].normal;
        double sigma_l = J_nq * ptpl_list[i].plane_cov * J_nq.transpose();

        M3D cov_lidar = ptpl_list[i].cov_lidar;
        M3D R_cov_Rt = s.rot.matrix() * s.offset_R_L_I.matrix() * cov_lidar * s.offset_R_L_I.matrix().transpose() * s.rot.matrix().transpose();

        double w = 1.0 / (sigma_l + norm_vec.transpose() * R_cov_Rt * norm_vec);

        // Accumulate
        int tid = omp_get_thread_num();
        Hs_planar[tid].noalias() += J.transpose() * w * J;
        bs_planar[tid].noalias() += J.transpose() * w * (-r);
        chi2_planar[tid] += w * r * r;
        used_planar[tid]++;
    }

    // Reduce threads
    cov H_final = cov::Zero();
    vectorized_state b_final = vectorized_state::Zero();
    int used_final = 0;
    double chi2_final = 0.0;

    for (int t = 0; t < NUM_THREADS; t++)
    {
        H_final += Hs_planar[t];
        b_final += bs_planar[t];
        used_final += used_planar[t];
        chi2_final += chi2_planar[t];
    }

    return {H_final, b_final, std::max(used_final, 1), chi2_final};
}

int MAP_::test_this(int maximum_iter, bool extrinsic_est,
                    PointCloudXYZI::Ptr &feats_down_body, std::unordered_map<VOXEL_LOC, OctoTree *> &searchGrid, const std::vector<M3D> &var_down_body)
{

    obj_struct status;
    status.valid = true;
    status.converge = true;

    int converged_times = 0;

    state x = x_;            // Current estimate
    state x_prop = x_;       // Prior mean
    cov P_prop = P_;         // Prior covariance
    cov Pinv = P_.inverse(); // 24x24
    // prior Jacobian J_p
    cov Jp = cov::Identity();

    int iteration_finished = 0;

    for (int iter = 0; iter < maximum_iter; ++iter)
    {
        iteration_finished = iter;

        cov JTJ = cov::Zero();
        vectorized_state JTr = vectorized_state::Zero();
        cov B = cov::Zero();

        double l = 1, weighted_squared_error = 0.;
        int residual_count = 0;

        const auto &[JTJ_mls, JTr_mls, da_mls, chi2_mls] = BuildSystem_(x, *this, feats_down_body, var_down_body, searchGrid);

        JTJ += JTJ_mls;
        JTr += JTr_mls;

        std::cout << "\nMLS register with " << da_mls << "/" << feats_down_body->size() << " planar points, chi2:" << chi2_mls << " fitness:" << chi2_mls / da_mls << std::endl;

        // PRIOR RESIDUAL
        vectorized_state e = boxminus(x, x_prop);

        V3D phi = e.block<3, 1>(R_ID, 0);

        cov Lambda;
        vectorized_state g;

        Jp.block<3, 3>(R_ID, R_ID) = Jr_inv(phi);

        // MAP NORMAL EQUATIONS
        Lambda = JTJ + Jp.transpose() * Pinv * Jp;
        g = JTr - Jp.transpose() * Pinv * e;

        vectorized_state dx = Lambda.ldlt().solve(g);
        // print_dx(dx);

        // Update state
        x = boxplus(x, dx);

        // CONVERGENCE CHECK
        status.converge = true;
        for (int j = 0; j < state_size; ++j)
        {
            if (std::fabs(dx[j]) > ESTIMATION_THRESHOLD_)
            {
                status.converge = false;
                break;
            }
        }

        if (status.converge)
        {
            converged_times++;
        }

        if (converged_times > 1 || iter == maximum_iter - 1)
        {
            e = boxminus(x, x_prop);

            phi = e.block<3, 1>(R_ID, 0);

            Jp.block<3, 3>(R_ID, R_ID) = Jr_inv(phi);

            // Final posterior covariance
            cov Lambda_final = JTJ + Jp.transpose() * Pinv * Jp;
            P_ = Lambda_final.inverse(); // traditional

            // Symmetrize
            P_ = 0.5 * (P_ + P_.transpose());

            x_ = x;
            break;
        }
    }

    std::cout << "update in " << iteration_finished << "/" << maximum_iter << " iterations, converged_times: " << converged_times << std::endl;

    return iteration_finished;
}
*/
#endif