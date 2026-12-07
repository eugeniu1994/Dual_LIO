#ifndef USE_POINTDEF_H1
#define USE_POINTDEF_H1

#pragma once
#define PCL_NO_PRECOMPILE

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <Eigen/Eigen>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <algorithm>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <pcl_conversions/pcl_conversions.h>
struct EIGEN_ALIGN16 PointType // point used for registration
{
  PCL_ADD_POINT4D; // This macro adds x, y, z fields
  float intensity;
  float time;                     // time in s relative to start of the scan
  uint16_t ring;

  // float nx;
  // float ny;
  // float nz;
  // uint16_t has_normal; //0 does not 1 has
  // float var; //variance of the radius

  // float x_i;float y_i;float z_i;
  // uint16_t scan_id;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW // For Eigen compatibility
};

POINT_CLOUD_REGISTER_POINT_STRUCT(
    PointType,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(float, time, time)
  (uint16_t, ring, ring)
  // (float, nx, nx)(float, ny, ny)(float, nz, nz)(uint16_t, has_normal, has_normal)(float, var, var)
  // (float, x_i, x_i)(float, y_i, y_i)(float, z_i, z_i)
  // (uint16_t, scan_id, scan_id)
)

typedef pcl::PointCloud<PointType> PointCloudXYZI;

struct VUX_PointType
{
  PCL_ADD_POINT4D;
  float echo_range; //! echo range in units of meter
  double time;      ////! time stamp in [s]
  double time_sorg; // The timestamp of the start of the rangegate (internal time).
  float amplitude;  //! relative amplitude in [dB]
  float reflectance;
  float deviation;
  unsigned segment; // segment number
  // bool is_line_end;
  int single_echo;
  float intensity;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

} EIGEN_ALIGN16; // Align the structure to 16-byte boundary for SSE optimizations

// Register your custom point type with PCL's point cloud library
POINT_CLOUD_REGISTER_POINT_STRUCT(VUX_PointType,
                                  (float, x, x)(float, y, y)(float, z, z)(float, echo_range, echo_range)(double, time, time)(double, time_sorg, time_sorg)(float, amplitude, amplitude)(float, reflectance, reflectance)(float, deviation, deviation)(unsigned, segment, segment)
                                  //(bool, is_line_end, is_line_end)
                                  (int, single_echo, single_echo)(float, intensity, intensity)) // Register custom fields


namespace hesai_ros
{
  struct EIGEN_ALIGN16 Point
  {
    PCL_ADD_POINT4D;
    float intensity;
    double timestamp;
    std::uint16_t ring;
    // float range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
} // namespace hesai_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(hesai_ros::Point,
  (float, x, x)(float, y, y)(float, z, z)
  (float, intensity, intensity)
  (double, timestamp, timestamp)
  (std::uint16_t, ring, ring)
  // (float, range, range)
)



//VLS128 point type
namespace velodyne_ros
{
  struct EIGEN_ALIGN16 Point
  {
    PCL_ADD_POINT4D;
    float intensity;
    std::uint16_t ring;
    std::int32_t time; 
    float distance;     // distance, return type coded in sign, negative -> 'last return'; positive -> 'strongest'
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW 
  };
};

POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (std::uint16_t, ring, ring)
  (std::int32_t, time, time)
  (float, distance, distance)
)


#endif