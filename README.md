# Dual-LIO

> Source code is being refactored and will be added shortly.

**Globally Accurate and Locally Consistent Forest Mapping through Dual-Registration LiDAR-Inertial Odometry, ALS Fusion, and Hierarchical Smoothing**

**Dual registration · ALS global anchoring · MLS-only hierarchical smoothing · test tree landmarks**

[![Graphical abstract: acquisition, online filtering, and hierarchical smoothing](assets/graphical_abstract.png)](assets/Abstract_updated.pdf)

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
      <a href="assets/data_collection.mp4">
        <img src="assets/demo_trees.gif"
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
      <a href="assets/BA_output.gif">
        <img src="assets/BA_output.gif"
             alt="Backpack MLS data collection"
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
    <td align="center" width="50%">
      <a href="assets/BA_output.gif">
        <img src="assets/BA_output.gif"
             alt="Backpack MLS data collection"
             width="auto" height="auto">
      </a>
      <br>
      <b>Hierarchical smoothing cloud</b>
    </td>
    <td align="center" width="50%">
      <a href="assets/smoothing_graph.mp4">
        <img src="assets/smoothing_graph.gif"
             alt="Aggressive motion"
             width="auto" height="auto">
      </a>
      <br>
      <b>Hierarchical smoothing graph</b>
    </td>
  </tr>
</table>

**Before → after smoothing:** forest geometry (top) and trajectory graph (bottom).

[![Before and after hierarchical BA smoothing](assets/ba_before_after.png)](assets/BA_before_after2.pdf)

[Watch map refinement](assets/smoothing_map.mp4)

**Reported results:** car (~5 km), ATE **1.7 m → 0.08 m** with ALS fusion; backpack, planar tree-location error **0.16 m → 0.09 m** with ALS fusion and smoothing.
