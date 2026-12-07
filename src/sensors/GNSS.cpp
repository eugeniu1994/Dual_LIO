#include "GNSS.hpp"
#include <GeographicLib/UTMUPS.hpp>

#include <proj.h>

// #include "matplotlibcpp.h"
// namespace plt = matplotlibcpp;

using namespace gnss;


void GNSS::Process(std::deque<gps_common::GPSFix::ConstPtr> &gps_buffer,
                   const double &lidar_time,
                   const V3D &MLS_pos, bool check_for_time_diff)
{
    gps_common::GPSFix::ConstPtr prev = nullptr;
    gps_common::GPSFix::ConstPtr next = nullptr;
    gps_common::GPSFix::ConstPtr best = nullptr;
    const int secondsInADay = 24 * 60 * 60;
    const int leapSeconds = 18;

    while (!gps_buffer.empty())
    {
        auto msg = gps_buffer.front();
        double t = msg->header.stamp.toSec();

        // std::cout << "\n\ngnss  time:" << t << std::endl;
        // std::cout << "lidar time:" << lidar_time << std::endl;

        if (t < lidar_time)
        {
            prev = msg;
            gps_buffer.pop_front();
        }
        else
        {
            next = msg;
            break;
        }
    }

    if (prev && next)
    {
        double t_prev = prev->header.stamp.toSec();
        double t_next = next->header.stamp.toSec();

        // std::cout << "\nt_prev:" << t_prev << std::endl;
        // std::cout << "t_next:" << t_next << std::endl;
        // std::cout << "lidar_time:" << lidar_time << std::endl;

        double alpha = (lidar_time - t_prev) / (t_next - t_prev);
        // std::cout << "gps   alpha:" << alpha << std::endl;
        alpha = std::max(0.0, std::min(1.0, alpha));
        // std::cout << "after alpha:" << alpha << std::endl;

        // Interpolate GPS absolute time
        double gps_prev = prev->time;
        double gps_next = next->time;

        double gps_interp = (1.0 - alpha) * gps_prev + alpha * gps_next;

        // Convert to UTC
        double utcTime = gps_interp - leapSeconds;

        tod = fmod(utcTime, secondsInADay);
        if (tod < 0)
            tod += secondsInADay;

        // std::cout << "Interpolated TOD : " << tod << std::endl;
        // auto offset = prev->time - prev->header.stamp.toSec();
        // auto tod2 = fmod(lidar_time + offset - leapSeconds, secondsInADay);
        // std::cout << "Interpolated TOD2: " << tod2 << std::endl;

        // TODO - fix this, use interpolation for all the fields
        if (fabs(t_prev - lidar_time) < fabs(t_next - lidar_time))
            best = prev;
        else
            best = next;

        
        // double offset = prev->time - prev->header.stamp.toSec(); // gnss utc time - ros time
        // double utcTime_for_lidar = lidar_time + offset - leapSeconds; 
        // tod = fmod(utcTime_for_lidar, secondsInADay);
    }
    else if (prev)
    {
        double dt = lidar_time - prev->header.stamp.toSec();
        std::cout<<"Have only prev GNSS"<<std::endl;
        best = prev;
        if (dt > 0.2) //0.1
        {
            std::cout<<"dt:"<<dt<<std::endl;
            std::cout << "lidar_time:" << lidar_time << ", raw gnss time:" << best->header.stamp.toSec() << std::endl;
            throw std::runtime_error("GNSS too old");
        }

        double offset = best->time - best->header.stamp.toSec(); // gnss utc time - ros time
        double utcTime_for_lidar = lidar_time + offset - leapSeconds; 
        tod = fmod(utcTime_for_lidar, secondsInADay);

        if (tod < 0)
            tod += secondsInADay;
    }
    else if (next)
    {
        double dt = next->header.stamp.toSec() - lidar_time;
        std::cout<<"Have only next GNSS"<<std::endl;
        best = next;
        if (dt > 0.2) //0.1
        {
            std::cout<<"dt:"<<dt<<std::endl;
            std::cout << "lidar_time:" << lidar_time << ", raw gnss time:" << best->header.stamp.toSec() << std::endl;
            throw std::runtime_error("GNSS too far in future");
        }

        double offset = best->time - best->header.stamp.toSec(); // gnss utc time - ros time
        double utcTime_for_lidar = lidar_time + offset - leapSeconds;
        tod = fmod(utcTime_for_lidar, secondsInADay);

        if (tod < 0)
            tod += secondsInADay;
    }
    else
    {
        throw std::runtime_error("No GNSS messages available, there is not reliable TOD");
    }

    gps_to_ros_offset = lidar_time - tod; // constant per scan
    // std::cout<<"gps_to_ros_offset:"<<gps_to_ros_offset<<std::endl;
    
    // std::ofstream foutMLS("/home/eugeniu/Desktop/gps_to_ros_offset_MLS.txt", std::ios::app);
    // foutMLS.setf(std::ios::fixed, std::ios::floatfield);
    // foutMLS.precision(20);
    // foutMLS << gps_to_ros_offset << std::endl;
    // foutMLS.close();

    gps_to_ros_offset = update(gps_to_ros_offset);

    // std::ofstream foutMLS2("/home/eugeniu/Desktop/gps_to_ros_offset_MLS_filt.txt", std::ios::app);
    // foutMLS2.setf(std::ios::fixed, std::ios::floatfield);
    // foutMLS2.precision(20);
    // foutMLS2 << gps_to_ros_offset << std::endl;
    // foutMLS2.close();



    //------------------------------------------------
    auto msg = best;
    V3D lla(msg->latitude, msg->longitude, msg->altitude);
    double easting, northing, height = msg->altitude;
    int zone;
    bool northp;

    double compas = msg->track;
    // compas += 90.; //shift to get the degrees from EAST/WEST
    // std::cout << "compas:" << compas << " degrees, rad:" << compas * M_PI / 180. << std::endl;
    compas = compas * M_PI / 180.;
    R_compas << cos(compas), -sin(compas), 0,
        sin(compas), cos(compas), 0,
        0, 0, 1; // Yaw rotation around the z-axis

    float noise_x = msg->position_covariance[0];
    float noise_y = msg->position_covariance[4];
    float noise_z = msg->position_covariance[8];
    gps_cov = V3D(noise_x, noise_y, noise_z);

    //  WEIGHTED AVERAGE lla of the current position
    if (!gps_init_origin)
    {
        if (gps_measurements.size() < 10) //
        {
            gps_measurements.push_back(lla);
            gps_covariances.push_back(gps_cov);

            GeographicLib::UTMUPS::Forward(lla[0], lla[1], zone, northp, easting, northing);
            V3D origin_enu_i = V3D(easting, northing, height);
            enu_measurements.push_back(origin_enu_i);
            std::cout<<"init zone:"<<zone<<std::endl;
            return;
        }
        else
        {
            // current averaged lla
            ref_gps_point_lla = computeWeightedAverage(gps_measurements, gps_covariances);
            std::cout << "ref_gps_point_lla:" << ref_gps_point_lla.transpose() << std::endl;
            gps_init_origin = true;
            gps_measurements.clear();
            gps_covariances.clear();
            enu_measurements.clear();

            GeographicLib::UTMUPS::Forward(ref_gps_point_lla[0], ref_gps_point_lla[1], zone, northp, easting, northing);
            origin_enu = V3D(easting, northing, height);
            std::cout<<"zone:"<<zone<<std::endl;

            // modification here, enu is the weighted average of all prev enu's
            // origin_enu = computeWeightedAverage(enu_measurements, gps_covariances);

            first_gps_pose = Sophus::SE3(Eye3d, origin_enu).inverse();
            std::cout << "first_gps_pose:\n"
                      << first_gps_pose.matrix() << std::endl;

            geo_converter.Reset(ref_gps_point_lla[0], ref_gps_point_lla[1], ref_gps_point_lla[2]); // set origin the current point
            return;
        }
    }

    // Convert Latitude and Longitude to UTM
    GeographicLib::UTMUPS::Forward(lla[0], lla[1], zone, northp, easting, northing);
    curr_enu = V3D(easting, northing, height);

    double x, y, z; // LLA->carthesian
    geo_converter.Forward(lla[0], lla[1], lla[2], x, y, z);
    carthesian = V3D(x, y, z); // this will be relative w.r.t. zero origin
    if (abs(carthesian.x()) > 10000 || abs(carthesian.x()) > 10000 || abs(carthesian.x()) > 10000)
    {
        ROS_INFO("Error origin : %f, %f, %f", carthesian(0), carthesian(1), carthesian(2));
        return;
    }

    calibrateGnssExtrinsic(MLS_pos);

    if (GNSS_extrinsic_init)
    {
        gps_pose = first_gps_pose * Sophus::SE3(Eye3d, (R_GNSS_to_MLS * curr_enu));
    }
    else
    {
        gps_pose = first_gps_pose * Sophus::SE3(Eye3d, curr_enu);
    }
    gps_pose.so3() = Sophus::SO3(R_compas);
}

void GNSS::calibrateGnssExtrinsic(const V3D &MLS_pos)
{
    if (!GNSS_extrinsic_init)
    {
        if (MLS_pos.norm() > .5) // start moving
        {
            all_gnss.push_back(carthesian);
            all_mls.push_back(MLS_pos);

            // std::cout << "GPS dist:" << carthesian.norm() << ", MLS dist:" << MLS_pos.norm() << std::endl;
            // double theta = gnss::findAngle(Zero3d, carthesian, Zero3d, MLS_pos); // in degrees
            // ind.push_back(all_theta.size());
            // all_theta.push_back(theta);

            double xy_range = std::sqrt(MLS_pos.x() * MLS_pos.x() + MLS_pos.y() * MLS_pos.y());

            if (xy_range > max_travelled_distance_for_initialization)
            {
                M3D R_svd;
                V3D t_svd;

                computeTransformation(all_gnss, all_mls, R_svd, t_svd);
                std::cout << "Translation vector t:\n"
                          << t_svd.transpose() << std::endl;
                double yaw_svd = std::atan2(R_svd(1, 0), R_svd(0, 0)) * (180.0 / M_PI);
                std::cout << "yaw_svd angle (degrees): " << yaw_svd << std::endl;

                theta_GPS_to_IMU = yaw_svd * M_PI / 180.0;

                R_GNSS_to_MLS << cos(theta_GPS_to_IMU), -sin(theta_GPS_to_IMU), 0,
                    sin(theta_GPS_to_IMU), cos(theta_GPS_to_IMU), 0,
                    0, 0, 1; // Yaw rotation around the z-axis

                // an approximation where is the GNSS antena
                first_gps_pose = Sophus::SE3(Eye3d, (R_GNSS_to_MLS * origin_enu)).inverse();

                GNSS_extrinsic_init = true;
            }
        }
    }
}

void GNSS::updateExtrinsic(const M3D &R_)
{
    R_GNSS_to_MLS = R_;
    first_gps_pose = Sophus::SE3(Eye3d, (R_GNSS_to_MLS * origin_enu)).inverse();
}

void GNSS::set_param(const double &GNSS_IMU_calibration_distance)
{
    max_travelled_distance_for_initialization = GNSS_IMU_calibration_distance;
}
