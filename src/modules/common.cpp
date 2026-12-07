#include "DataHandler.hpp"

void DataHandler::publish_odometry(const ros::Publisher &pubOdomAftMapped)
{
    // defined globally nav_msgs::Odometry odomAftMapped

    odomAftMapped.header.frame_id = "world";
    odomAftMapped.child_frame_id = "MLS"; //"MLS" moves relative to "world"
    odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);

    if (is_online)
    {
        // add velocity to odomAftMapped
        V3D velocity_world = state_point.vel;
        const Eigen::Vector3d velocity_imu = state_point.rot.matrix().transpose() * velocity_world;

        odomAftMapped.twist.twist.linear.x = velocity_imu[0];
        odomAftMapped.twist.twist.linear.y = velocity_imu[1];
        odomAftMapped.twist.twist.linear.z = velocity_imu[2];

        std::cout << "velocity_world (world):" << velocity_world.transpose() << std::endl;
        std::cout << "velocity_imu     (imu):" << velocity_imu.transpose() << std::endl;
        std::cout << "observer pose:" << state_point.pos.transpose() << std::endl;
    }

    pubOdomAftMapped.publish(odomAftMapped);

    auto P = estimator_.get_P();

    double artificial_Scale = 10; // only for visualization
    // float64[36] covariance,  its a 6x6 mat
    for (int i = 0; i < 6; i++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i * 6 + 0] = artificial_Scale * P(k, 3);
        odomAftMapped.pose.covariance[i * 6 + 1] = artificial_Scale * P(k, 4);
        odomAftMapped.pose.covariance[i * 6 + 2] = artificial_Scale * P(k, 5);
        odomAftMapped.pose.covariance[i * 6 + 3] = artificial_Scale * P(k, 0);
        odomAftMapped.pose.covariance[i * 6 + 4] = artificial_Scale * P(k, 1);
        odomAftMapped.pose.covariance[i * 6 + 5] = artificial_Scale * P(k, 2);
    }

    static tf::TransformBroadcaster br;
    tf::Transform transform;
    tf::Quaternion q;
    transform.setOrigin(tf::Vector3(odomAftMapped.pose.pose.position.x,
                                    odomAftMapped.pose.pose.position.y,
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation(q);
    br.sendTransform(tf::StampedTransform(transform, odomAftMapped.header.stamp, "world", "MLS"));

    // tf::Transform transform_inv = transform.inverse();
    // static tf::TransformBroadcaster br2;
    // br2.sendTransform(tf::StampedTransform(transform_inv, odomAftMapped.header.stamp, "MLS", "world"));
}

void DataHandler::publish_transform(const Sophus::SE3 &T, const double &time, const std::string &from, const std::string &to)
{
    tf::Transform transform;
    tf::Quaternion q;
    static tf::TransformBroadcaster br;

    const auto t = T.translation();
    const auto R = T.so3().matrix();

    transform.setOrigin(tf::Vector3(t[0], t[1], t[2]));
    Eigen::Quaterniond quat_(R);
    q = tf::Quaternion(quat_.x(), quat_.y(), quat_.z(), quat_.w());
    transform.setRotation(q);
    br.sendTransform(tf::StampedTransform(transform, ros::Time().fromSec(time), from, to));
}

void DataHandler::publish_map(const ros::Publisher &pubLaserCloudMap)
{
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "world";
    pubLaserCloudMap.publish(laserCloudMap);
}

void DataHandler::publish_map2(const ros::Publisher &pubLaserCloudMap, const PointCloudXYZI::Ptr &cloud)
{
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*cloud, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "world";
    pubLaserCloudMap.publish(laserCloudMap);
}

bool DataHandler::gps_cbk(const gps_common::GPSFix::ConstPtr &msg)
{
    auto status = msg->status.status;
    if (status != 0)
    {
        std::cout << "GNSS status:" << status << std::endl;
        std::cout << "GNSS Unable to get a fix on the location." << std::endl;
        return false;
    }

    double timestamp = msg->header.stamp.toSec();

    if (timestamp < last_timestamp_gnss)
    {
        std::cout << "RAW GNSS loop back, clear buffer - CHECK THE DATA, THERE IS SOMETHING WRONG WITH TIMING" << std::endl;
        std::cout << "last_timestamp_gnss:" << last_timestamp_gnss << std::endl;
        std::cout << "New gnss time:" << timestamp << std::endl;
        std::cin.get();
        // gps_buffer.clear();
        return false;
    }

    if (std::isnan(msg->latitude + msg->longitude + msg->altitude))
    {
        std::cout << "is nan GPS" << std::endl;
        return false;
    }

    last_timestamp_gnss = timestamp;
    gps_buffer.push_back(msg);
    return true;
}

void DataHandler::imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in)
{
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));
    msg->header.stamp = ros::Time().fromSec(msg_in->header.stamp.toSec() + time_diff_lidar_to_imu);

    std::lock_guard<std::mutex> lk(mtx_buffer);

    if (!_imu_init)
    {
        _imu_init = true;
        _first_imu_time = msg_in->header.stamp.toSec();
    }

    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        std::cout << "change IMU time with timediff_lidar_wrt_imu:" << timediff_lidar_wrt_imu << std::endl;
        msg->header.stamp =
            ros::Time().fromSec(timediff_lidar_wrt_imu + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    if (timestamp < last_timestamp_imu)
    {
        std::cout << "imu loop back, clear buffer - CHECK THE DATA, THERE IS SOMETHING WRONG WITH TIMING" << std::endl;
        ROS_WARN("imu loop back, clear buffer");
        std::cout << "last_timestamp_imu:" << last_timestamp_imu << std::endl;
        std::cout << "New imu time:" << timestamp << std::endl;
        // std::cin.get();
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;
    imu_buffer.push_back(msg);
}

#ifdef BUILD_LIVOX
void DataHandler::livox_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg)
{
    std::cout << "Received Livox point cloud with " << msg->point_num << " points." << std::endl;

    std::lock_guard<std::mutex> lk(mtx_buffer);

    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        lidar_status = false;
        ROS_ERROR("lidar loop back, clear buffer - CHECK THE DATA - THERE IS AN ISSUE IN TIME SYNC");
        std::cout << "last_timestamp_lidar:" << last_timestamp_lidar << std::endl;
        std::cout << "New scan time:" << msg->header.stamp.toSec() << std::endl;
        double diff = last_timestamp_lidar - msg->header.stamp.toSec();
        std::cout << "Found a lidar time hop diff:" << diff << std::endl;
        std::cout << "lidar_buffer:" << lidar_buffer.size() << ", imu_buffer:" << imu_buffer.size() << std::endl;

        return; // drop this scan
    }

    if (!_lidar_init)
    {
        _lidar_init = true;
        _first_lidar_time = msg->header.stamp.toSec();
    }

    last_timestamp_lidar = msg->header.stamp.toSec();
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty())
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n", last_timestamp_imu, last_timestamp_lidar);
        std::cout << "dt:" << abs(last_timestamp_imu - last_timestamp_lidar) << std::endl;
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar - last_timestamp_imu;

        // imu_buffer.clear();// ADDED NEW FOR SYNC
        // last_timestamp_imu = last_timestamp_lidar;// ADDED NEW FOR SYNC

        std::cout << "Self sync IMU and LiDAR, time diff is " << timediff_lidar_wrt_imu << std::endl;
    }

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    // msg2cloud(msg, ptr);
    {
        if (!msg || msg->points.empty())
            return;

        if (point_step <= 0)
        {
            ROS_ERROR_THROTTLE(1.0, "point_step must be greater than zero");
            return;
        }

        const std::size_t n = msg->points.size();
        const std::size_t step = static_cast<std::size_t>(point_step);

        // Round up: the loop may select one more point than n / step.
        ptr->resize(n / step + (n % step != 0));

        const std::int64_t first_offset_ns = static_cast<std::int64_t>(msg->points.front().offset_time);
        std::size_t index = 0;
        for (std::size_t i = 0; i < n; i += step)
        {
            const auto &point = msg->points[i];
            const double range_sq =
                static_cast<double>(point.x) * point.x +
                static_cast<double>(point.y) * point.y +
                static_cast<double>(point.z) * point.z;

            if (range_sq < min_dist_sq || range_sq > max_dist_sq)
                continue;

            auto &out = ptr->points[index];

            out.x = point.x;
            out.y = point.y;
            out.z = point.z;
            out.intensity = static_cast<float>(point.reflectivity);

            // Subtract as signed integers before converting ns to seconds.
            out.time = (static_cast<std::int64_t>(point.offset_time) - first_offset_ns) * 1e-9;
            out.ring = point.line;
            ++index;
        }

        ptr->resize(index);
        ptr->is_dense = true;
    }

    sensor_msgs::PointCloud2::Ptr fake_msg(new sensor_msgs::PointCloud2);
    pcl::toROSMsg(*ptr, *fake_msg);
    fake_msg->header.stamp.fromSec(last_timestamp_lidar);
    fake_msg->header.frame_id = "world";

    lidar_buffer.push_back(ptr);
    original_lidar_msgs.push_back(fake_msg);
    time_buffer.push_back(msg->header.stamp.toSec());
    lidar_status = true;
}
#endif

void DataHandler::pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
    // std::cout<<"\npcl_cbk msg_in->header.stamp.toSec()->"<<msg_in->header.stamp.toSec()<<", lidar_buffer:"<<lidar_buffer.size()<<std::endl;
    // sensor_msgs::PointCloud2::Ptr msg(new sensor_msgs::PointCloud2(*msg_in));
    // msg->header.stamp = ros::Time().fromSec(msg_in->header.stamp.toSec() - 33.7911);

    std::lock_guard<std::mutex> lk(mtx_buffer);

    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        lidar_status = false;
        ROS_ERROR("lidar loop back, clear buffer - CHECK THE DATA - THERE IS AN ISSUE IN TIME SYNC");
        std::cout << "last_timestamp_lidar:" << last_timestamp_lidar << std::endl;
        std::cout << "New scan time:" << msg->header.stamp.toSec() << std::endl;
        double diff = last_timestamp_lidar - msg->header.stamp.toSec();
        std::cout << "Found a lidar time hop diff:" << diff << std::endl;
        std::cout << "lidar_buffer:" << lidar_buffer.size() << ", imu_buffer:" << imu_buffer.size() << std::endl;

        // std::cout<<"Press enter to continue..."<<std::endl;
        // std::cin.get();

        // throw std::runtime_error("LiDAR timing issues");
        return; // drop this scan
    }

    if (!_lidar_init)
    {
        _lidar_init = true;
        _first_lidar_time = msg->header.stamp.toSec();
    }

    last_timestamp_lidar = msg->header.stamp.toSec();
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty())
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n", last_timestamp_imu, last_timestamp_lidar);
        std::cout << "dt:" << abs(last_timestamp_imu - last_timestamp_lidar) << std::endl;
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar - last_timestamp_imu;

        // imu_buffer.clear();// ADDED NEW FOR SYNC
        // last_timestamp_imu = last_timestamp_lidar;// ADDED NEW FOR SYNC

        std::cout << "Self sync IMU and LiDAR, time diff is " << timediff_lidar_wrt_imu << std::endl;
    }

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    msg2cloud(msg, ptr);

    lidar_buffer.push_back(ptr);
    original_lidar_msgs.push_back(msg);
    time_buffer.push_back(msg->header.stamp.toSec());
    lidar_status = true;
}

static bool msg_is_from_hesai_ros_point(const sensor_msgs::PointCloud2::ConstPtr &msg,
                                        std::string &why)
{
    static const char *names[6] = {"x", "y", "z", "intensity", "timestamp", "ring"};
    static const uint8_t types[6] = {7, 7, 7, 7, 8, 4};
    static const uint32_t offs[6] = {0, 4, 8, 16, 24, 32};

    std::ostringstream ss;
    if (msg->fields.size() != 6)
    {
        ss << "fields.size()=" << msg->fields.size();
        why = ss.str();
        return false;
    }

    for (size_t i = 0; i < 6; ++i)
    {
        const auto &f = msg->fields[i];
        if (f.name != names[i] || f.count != 1 || f.datatype != types[i] || f.offset != offs[i])
        {
            ss << "field[" << i << "] got {" << f.name << ", off=" << f.offset
               << ", type=" << int(f.datatype) << ", count=" << f.count << "} expected {"
               << names[i] << ", off=" << offs[i] << ", type=" << int(types[i]) << "}";
            why = ss.str();
            return false;
        }
    }
    if (msg->point_step != sizeof(hesai_ros::Point))
    {
        ss << "point_step=" << msg->point_step << " sizeof=" << sizeof(hesai_ros::Point);
        why = ss.str();
        return false;
    }

    if (msg->is_bigendian)
    {
        why = "big endian";
        return false;
    }

    const size_t expected = size_t(msg->width) * msg->height * msg->point_step;
    if (msg->data.size() < expected)
    {
        ss << "data.size()=" << msg->data.size() << " < " << expected;
        why = ss.str();
        return false;
    }

    return true;
}

void DataHandler::msg2cloud(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
    double first_point_time, range;
    size_t index;

    double scan_dt = 0.1;
#ifdef fake_point_times
    std::cout << "Fake the points timestamps..." << std::endl;
#endif

    switch (lidar_type)
    {
    case Hesai:
        // std::cout << "Hesai" << std::endl;
        {
            pcl::PointCloud<hesai_ros::Point> pl_orig;
            int n;
            const hesai_ros::Point *pts;
            std::string why;

            //     if (msg_is_from_hesai_ros_point(msg, why))
            //     {
            //         pts = reinterpret_cast<const hesai_ros::Point *>(msg->data.data());
            //         n = msg->width;
            //     }
            //     else
            //     {
            //         std::cout << "\n\n\n\n msg_is_from_hesai_ros_point failed \n\n\n\n"
            //                   << std::endl;
            //                   ROS_WARN_STREAM("fast path failed: " << why
            // << " | seq=" << msg->header.seq << " frame=" << msg->header.frame_id
            // << " w=" << msg->width << " h=" << msg->height
            // << " step=" << msg->point_step << " row_step=" << msg->row_step
            // << " data=" << msg->data.size());

            pcl::fromROSMsg(*msg, pl_orig);
            pts = pl_orig.points.data();
            n = pl_orig.points.size();
            //}

            if (n > 1)
            {
                const double point_dt = scan_dt / (n - 1);

                pcl_out->resize(n / point_step);
                first_point_time = pts[0].timestamp;

                // std::cout<<"first_point_time:"<<first_point_time<<", last point time:"<<pl_orig.points[n-1].timestamp<<std::endl;

                index = 0;
                for (int i = 0; i < n; i += point_step)
                {
                    const auto &point = pts[i];
                    range = point.x * point.x + point.y * point.y + point.z * point.z;

                    if (range < min_dist_sq || range > max_dist_sq)
                        continue;

                    // Assign to the preallocated index
                    pcl_out->points[index].x = point.x;
                    pcl_out->points[index].y = point.y;
                    pcl_out->points[index].z = point.z;
                    pcl_out->points[index].intensity = point.intensity;               // sqrt(sqrt(range));             // Save the sqrt range in the intensity field
                    pcl_out->points[index].time = point.timestamp - first_point_time; // Time relative to first point
                                                                                      // Relative point time in seconds
#ifdef fake_point_times
                    pcl_out->points[index].time = i * point_dt;
#else
                    pcl_out->points[index].time = point.timestamp - first_point_time;
#endif

                    pcl_out->points[index].ring = point.ring;
                    index++;
                }
                pcl_out->resize(index);
            }
        }
        break;

    case VLS128:

        // std::cout << "VLS128 not implemented" << std::endl;

        // std::string fields = pcl::getFieldsList(*msg);
        // std::cout << "Available fields in PointCloud2: " << fields << std::endl;
        // std::cout << "PointCloud2 Fields:\n";
        // for (const auto &field : msg->fields)
        // {
        //     std::cout << "  Name: " << field.name
        //               << ", Offset: " << field.offset
        //               << ", Datatype: " << static_cast<int>(field.datatype)
        //               << ", Count: " << field.count << std::endl;
        // }
        {
            pcl::PointCloud<velodyne_ros::Point> pl_orig;
            pcl::fromROSMsg(*msg, pl_orig);

            int n = static_cast<int>(pl_orig.points.size());
            pcl_out->clear();

            if (n > 1)
            {
                first_point_time = pl_orig.points.front().time;
                const double point_dt = scan_dt / (n - 1);

                pcl_out->resize((n + point_step - 1) / point_step);
                index = 0;
                const double first_time_ns = static_cast<double>(pl_orig.points.front().time);
                // std::cout << "first_time_ns:" << first_time_ns << std::endl;
                // std::cout << "first_point_time:" << first_point_time << ", last point time:" << pl_orig.points[n - 1].time << std::endl;

                for (int i = 0; i < n; i += point_step)
                {
                    const auto &point = pl_orig.points[i];

                    range = point.x * point.x + point.y * point.y + point.z * point.z;

                    if (range < min_dist_sq || range > max_dist_sq || point.distance < 0.0)
                        continue;

                    auto &out = pcl_out->points[index];

                    out.x = point.x;
                    out.y = point.y;
                    out.z = point.z;
                    out.intensity = point.intensity;
                    out.ring = point.ring;

// Relative point time in seconds
#ifdef fake_point_times
                    out.time = i * point_dt;
#else
                    out.time = (static_cast<double>(point.time) - first_time_ns) * 1e-9;
#endif

                    index++;
                }

                pcl_out->resize(index);

                // if (!pcl_out->empty())
                // {
                //     std::cout << "First: " << pcl_out->points.front().time << ", last: " << pcl_out->points.back().time << std::endl;
                // }
            }
        }

        break;

    case Ouster:
        std::cout << "Ouster not implemented" << std::endl;
        break;

        // TODO: add support for more lidars

    default:
        std::cout << "Unknown LIDAR type:" << lidar_type << std::endl;
        break;
    }
}

bool DataHandler::sync_packages(MeasureGroup &meas)
{
    std::lock_guard<std::mutex> lk(mtx_buffer);
    if (lidar_buffer.empty() || imu_buffer.empty())
    {
        if (!is_online)
        {
            std::cout << "\n sync_packages lidar_buffer:" << lidar_buffer.size() << ", imu_buffer:" << imu_buffer.size() << std::endl;
        }
        return false;
    }

    // Load the front lidar scan once
    if (!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_msg = original_lidar_msgs.front();
        meas.lidar_beg_time = time_buffer.front() + meas.lidar->points.front().time;
        lidar_end_time = time_buffer.front() + meas.lidar->points.back().time;
        meas.lidar_end_time = lidar_end_time;
        lidar_pushed = true;
    }

    // Wait until IMU has data past the scan end
    if (last_timestamp_imu < lidar_end_time)
        return false;

    meas.imu.clear();

    while (!imu_buffer.empty())
    {
        double imu_time = imu_buffer.front()->header.stamp.toSec();

        if (imu_time > lidar_end_time)
        {
            // std::cout << "IMU time from future, imu_time:" << imu_time << ", lidar_end_time:" << lidar_end_time << std::endl;
            // meas.imu.push_back(imu_buffer.front()); // keep one future IMU
            // imu_buffer.pop_front();
            break;
        }

        if (imu_time < meas.lidar_beg_time) // some imu before the start of the scan
        {
            imu_buffer.pop_front();
            continue;
        }

        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    if (meas.imu.empty())
    {
        ROS_WARN("sync_packages: no IMU data covers scan [%.3f, %.3f]",
                 meas.lidar_beg_time, lidar_end_time);
        lidar_buffer.pop_front();
        time_buffer.pop_front();
        original_lidar_msgs.pop_front();
        lidar_pushed = false;
        return false;
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    original_lidar_msgs.pop_front();
    lidar_pushed = false;
    return true;
}
