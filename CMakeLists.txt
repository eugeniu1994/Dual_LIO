cmake_minimum_required(VERSION 3.0.2)
project(map_lio)

SET(CMAKE_BUILD_TYPE "Release")  #Release Debug
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread ") 

#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native -DNDEBUG")  #this will make the execution fast and compilation slow 

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
SET(GCC_COVERAGE_LINK_FLAGS "-lstdc++fs")

set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};/usr/share/cmake/geographiclib")


#to catch the errors in the code, and to use the address sanitizer
# add_compile_options(-fsanitize=address -fno-omit-frame-pointer -g)
# add_link_options(-fsanitize=address)

option(BUILD_LIVOX "Enable LIVOX driver" ON)
if(BUILD_LIVOX)
  message(STATUS "Build with LIVOX driver")
  add_definitions(-DBUILD_LIVOX)
  find_package(livox_ros_driver REQUIRED)
  include_directories(${livox_ros_driver_INCLUDE_DIRS}) 
endif()


option(USE_ALS "Enable ALS" OFF) #use prior ALS map 
option(BUILD_SMOOTHING "Build the smoothing module" OFF) 

option(BUILD_WITH_TREES "Use trees in the registration" ON) 



find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rosbag
  rospy
  sensor_msgs
  std_msgs
  tf
  gps_common
  eigen_conversions
)



find_package(OpenMP REQUIRED) 
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")
add_definitions(-DMP_EN)
find_package(PCL REQUIRED COMPONENTS common io kdtree)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED )
find_package(GeographicLib REQUIRED) #required for GNSS stuff

if(PCL_FOUND)
  message(WARNING "PCL_VER: ${PCL_VERSION}, and PCL_DIR: ${PCL_INCLUDE_DIRS}")
endif()
if(Eigen3_FOUND)
  message(WARNING "EIGEN_VER: ${EIGEN3_VERSION_STRING}, and Eigen DIR: ${EIGEN3_INCLUDE_DIR}")
endif()

SET(MAIN_SOURCE_FILES_ESTIM src/sensors/IMU.cpp src/sensors/GNSS.cpp src/utils.cpp src/estimators/Estimator.cpp 
  src/modules/common.cpp) 

  
if(USE_ALS)
    message(STATUS "Build with ALS module")
    add_definitions(-DUSE_ALS)
    SET(MAIN_SOURCE_FILES_ESTIM ${MAIN_SOURCE_FILES_ESTIM} src/estimators/ALS.cpp ) 
    find_package(libLAS REQUIRED) #required to read las files-----------------------------------
    message(libLAS_FOUND: ${libLAS_FOUND})
    message(STATUS "libLAS_FOUND is set to ${libLAS_FOUND}")
    set(LIBLAS_LIBRARIES "las")
    link_directories(${LIBLAS_LIBRARY_DIRS})
endif()

SET(TARGET_LINK_LIBS ${catkin_LIBRARIES} ${PYTHON_LIBRARIES} ${PCL_LIBRARIES} Sophus 
${GCC_COVERAGE_LINK_FLAGS} ${GeographicLib_LIBRARIES} ${LIBLAS_LIBRARIES} OpenMP::OpenMP_CXX ) 


find_package(GTSAM REQUIRED)
set(TARGET_LINK_LIBS ${TARGET_LINK_LIBS} gtsam)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${Sophus_INCLUDE_DIRS}
  ${LIBLAS_INCLUDE_DIRS}
  include
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp rospy std_msgs 
  DEPENDS EIGEN3 PCL GTSAM
  INCLUDE_DIRS   
)

    message(STATUS "Build with VOXEL_Hash map")
    # include(third_party/find_dependencies.cmake) #todo - fix this, easy to install robin map
    SET(MAIN_SOURCE_FILES_ESTIM ${MAIN_SOURCE_FILES_ESTIM} src/data_structures/VoxelHashMap.cpp )

    if(BUILD_WITH_TREES)
      add_definitions(-DBUILD_WITH_TREES)
      message(STATUS "Build with TREES")
      SET(MAIN_SOURCE_FILES_ESTIM ${MAIN_SOURCE_FILES_ESTIM} src/estimators/cloudProcessing.cpp )
    endif()

# stable working version 
add_executable(estimate_map src/main.cpp src/modules/DataHandler.cpp ${MAIN_SOURCE_FILES_ESTIM} ) 
target_link_libraries(estimate_map ${TARGET_LINK_LIBS}) 


if(BUILD_SMOOTHING)
    message(STATUS "Build smoothing module")
       add_executable(hba_smoother src/hba/hba_node.cpp src/hba/hba.cpp src/hba/voxel_plane_factor.cpp src/hba/visualizer.cpp src/utils.cpp)
    target_link_libraries(hba_smoother ${TARGET_LINK_LIBS} stdc++fs)

endif()
