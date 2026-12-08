# Dual-LIO

> Source code is being refactored and will be accordingly modified shortly

> todo: add the clean Smoothing part

## Work in Progress
This code was developed as part of the work for the paper:
**Globally Accurate and Locally Consistent Forest Mapping through Dual-Registration LiDAR-Inertial Odometry, ALS Fusion, and Hierarchical Smoothing**

**Dual registration · ALS global anchoring · MLS-only hierarchical smoothing · test tree landmarks**

[![Graphical abstract: acquisition, online filtering, and hierarchical smoothing](assets/graphical_abstract.png)](assets/Abstract_updated.pdf)

##  Features

- **Dual-LIO** dual registration based on a single MAP estimator  
- **Robust data-driven covariances**   
- **Tightly fusion with prior map**:  Airborn laser data was used in the paper
- **Integration of the tree landmarks**:  using a point-to-cylinder constraint function from forest tree fitting 

## 1. Forest data collection

Car-mounted and backpack mobile laser scanning (MLS): **LiDAR + IMU**, beneath forest canopies. 

<table>
  <tr>
    <td align="center" width="50%">
      <a href="assets/data_collection.mp4">
        <img src="assets/data_collection.gif"
             alt="Backpack MLS data collection"
             width="400" height="225">
      </a>
      <br>
      <b>Backpack data collection</b>
    </td>
    <td align="center" width="50%">
      <a href="assets/x_phone.mp4">
        <img src="assets/x_phone.gif"
             alt="Aggressive motion"
             width="400" height="225">
      </a>
      <br>
      <b>Aggressive motion</b>
    </td>
  </tr>
</table>

## 2. Online filtering: Dual-LIO + ALS 

**Scan-to-map + map-to-scan** planar residuals, kept as separate constraints with their own geometric uncertainty weights. Sparse ALS priors constrain global drift directly, without tree-landmark extraction.

<table>
  <tr>
    <td align="center" width="50%">
      <a href="assets/online_filtering">
        <img src="assets/online_filtering.gif"
             alt="Backpack MLS data collection"
             width="400" height="225">
      </a>
      <br>
      <b>Online trajectory estimation and forest mapping</b>
    </td>
    <td align="center" width="50%">
      <a href="assets/online_filtering">
        <img src="assets/demo_trees.gif"
             alt="Aggressive motion"
             width="400" height="225">
      </a>
      <br>
      <b>Tree landmark example</b>
    </td>
  </tr>
</table>

An example of integrating the prior ALS map (grey), the GNSS is shown in red
<table>
  <tr>
    <td align="center" width="100%">
      <a href="assets/ALS_integration.gif">
        <img src="assets/ALS_integration.gif"
             alt="ALS_integration"
             width="auto" height="auto">
      </a>
      <br>
      <b>ALS integration (gray) example</b>
    </td>
  </tr>
</table>


## 3. Hierarchical BA smoothing

**Overlapping windows of consecutive scans + spatially overlapping revisits.** Hierarchical bundle adjustment jointly refines poses using current MLS geometry only, improving local consistency without adding further ALS constraints.

<table>
  <tr>
    <td align="center" width="70%">
      <a href="assets/smoothing.gif">
        <img src="assets/smoothing.gif"
             alt="smoothing.gif"
             width="auto" height="auto">
      </a>
      <br>
      <b>Hierarchical smoothing hierarchy</b>
    </td>
    <td align="center" width="30%">
      <a href="assets/smoothing_graph.mp4">
        <img src="assets/smoothing_graph.gif"
             alt="Final graph"
             width="auto" height="auto">
      </a>
      <br>
      <b>Hierarchical smoothing hierarchy</b>
    </td>
  </tr>
</table>

**Before → after smoothing:** forest geometry (top) and trajectory graph (bottom).

[![Before and after hierarchical BA smoothing](assets/ba_before_after.png)](assets/BA_before_after2.pdf)

[Watch map refinement](assets/smoothing_map.mp4)

# Dependencies

To build and run this project, the following libraries are required:

- [Eigen]([http://eigen.tuxfamily.org](https://libeigen.gitlab.io/))
- [PCL (Point Cloud Library)](http://pointclouds.org)
- [Sophus]
- For prior map usage with ALS data (`.las` files), the [LASTools](https://lastools.github.io/) library is required.
---

```bash
# Detect ROS version automatically
ROS_DISTRO=$(. /opt/ros/*/setup.bash 2>/dev/null && echo $ROS_DISTRO)

if [ -z "$ROS_DISTRO" ]; then
    echo "ROS not found. Please install ROS first."
    exit 1
fi

echo "Detected ROS distro: $ROS_DISTRO"

sudo apt-get update && sudo apt-get install -y \
    ros-$ROS_DISTRO-pcl-ros \
    ros-$ROS_DISTRO-gps-common \
    ros-$ROS_DISTRO-geodesy \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-joint-state-publisher \
    ros-$ROS_DISTRO-hector-trajectory-server \
    ros-$ROS_DISTRO-hector-map-server \
    libyaml-cpp-dev libeigen3-dev libpcl-dev \
    libgeographic-dev geographiclib-tools \
    libgoogle-glog-dev libgflags-dev libsuitesparse-dev

echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
```
```bash
# ===== Build Sophus (from third_party) =====
cd third_party/Sophus
rm -rf build
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON
make -j$(nproc)
sudo make install
sudo ldconfig
cd ../../..
```
```bash
#YOU CAN SKIP THESE IF NOT PRIOR ALS MAP IS USED
# ===== Build LASzip (from third_party) =====
cd third_party/LASzip
rm -rf build
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig
cd ../../..

# ===== Build libLAS (from third_party) =====
cd third_party/libLAS
rm -rf build
mkdir build && cd build
cmake .. \
    -DWITH_GDAL=OFF \
    -DWITH_GEOTIFF=ON \
    -DBUILD_TESTS=OFF
make -j$(nproc)
sudo make install
sudo ldconfig
cd ../../..
```

#  Build Instructions

```sh
cd ~/catkin_ws/src/ #change this according to your system
git clone https://github.com/eugeniu1994/Dual_LIO.git
cd ..
```

### Lidar-Inertial Navigation only (no prior map / ALS)
```bash
catkin_make -DCATKIN_WHITELIST_PACKAGES="map_lio" -DUSE_ALS=OFF
```
## If you want to use prior ALS map data: 
```bash
catkin_make -DCATKIN_WHITELIST_PACKAGES="map_lio" -DUSE_ALS=ON
```

For BA smoothing, enable the -DBUILD_SMOOTHING=ON

## 📦 Dataset  
Download the toy example ROS bag dataset for quick testing:  
🔗 [Toy Example ROS Bag]( https://drive.google.com/file/d/1uCoBnLeaZuqW00wt41YLrFWCleYauWaX/view?usp=sharing )


##  Usage

Example of running the filter system with ROS:
```bash
roslaunch map_lio hesai_register.launch bag_file:=bag_file_path/example.bag
```

COnfigure the hesay.yaml file 
-set up your extrinsics, 
-set the use_als_update=true or false, and use_trees=true for using trees landmaks


Run the smoothing
```bash
roslaunch map_lio Smooth.launch
```

see the extra config for smoothing in hba.yaml file, the default data path is taken from hesai.yaml
rewuires scans and trajectory


🛠️# TODO

-Add support for different LiDARs (currently only Hesai and Livox are supported)

Note: 
-The ALS dataset cannot be redistributed because its license does not permit resharing. However, the data can be obtained directly from the National Land Survey of Finland:https://www.maanmittauslaitos.fi/en/maps-and-spatial-data/datasets-and-interfaces/product-descriptions/laser-scanning-data-5-p
The released code assumes that the prior map is supplied as 50 × 50 m tiles in LAS format. Please contact the maintainer for extra support.

## ⚖️ License
Academic Research Use Only
This software is provided for academic research purposes only. It is not licensed for commercial use.
By downloading or using this software, you agree to use it solely for non-commercial, research-oriented purposes.
For commercial licensing inquiries, please contact the authors.


📧 Maintainer
Eugeniu Vezeteu
📩 vezeteu.eugeniu@yahoo.com

