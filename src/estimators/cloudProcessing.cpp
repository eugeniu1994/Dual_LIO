#include "cloudProcessing.hpp"

#include "utils.h"

#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/segmentation/sac_segmentation.h>

// ground detection stuff-----------------------------------------------------------
void GridMapGroundRemoval::detectGround(PointCloudXYZI::Ptr &src_frame) const
{
    if (!src_frame || src_frame->empty())
        return;

    const std::size_t N = src_frame->size();
    std::vector<double> rx(N), ry(N), rz(N);

    ElevationMap emap;
    emap.reserve(N);

    const bool &store_vals = cfg_.use_median_filter;

    for (std::size_t i = 0; i < N; ++i)
    {
        const auto &pt = src_frame->points[i];

        rx[i] = pt.x;
        ry[i] = pt.y;
        rz[i] = pt.z;

        emap[worldToCell(rx[i], ry[i])].update(rz[i], store_vals);
    }

    if (cfg_.use_median_filter)
    {
        // for (auto &[key, cell] : emap)
        // {
        //     cell.z_min = cell.median(); // overwrite with robust estimate
        // }
    }

    for (std::size_t i = 0; i < N; ++i)
    {
        auto &pt = src_frame->points[i];
        auto it = emap.find(worldToCell(rx[i], ry[i]));

        // Too few points in cell -> treat as obstacle
        if (it == emap.end() || it->second.count < cfg_.min_points_in_cell)
        {
            pt.intensity = -1.f;
            continue;
        }

        const ElevationCell &cell = it->second;
        const double dz = rz[i] - cell.z_min; // height above reference

        const bool is_ground =
            (dz >= static_cast<double>(cfg_.ground_low_thr)) &&
            (dz <= static_cast<double>(cfg_.ground_high_thr)) &&
            (rz[i] < static_cast<double>(cfg_.max_ground_height));

        pt.intensity = is_ground ? 0.f : -1.f;
    }
}

// non ground segmentation stuff-----------------------------------------------------
void CVC::process(pcl::PointCloud<PointType> &cloud_gravity_aligned, bool debug)
{
    // Reset per-frame state
    min_range_ = std::numeric_limits<float>::max();
    max_range_ = std::numeric_limits<float>::lowest();
    length_ = width_ = height_ = 0;
    original_indices_.clear();
    cluster_to_indices.clear();

    std::vector<PointAPR> capr; // this will skip the ground points with intensity 0, cluster only non ground
    calculateAPR(cloud_gravity_aligned, capr);

    std::unordered_map<int, Voxel> hash_table;
    hash_table.reserve(capr.size());
    build_hash_table(capr, hash_table);
    std::vector<int> cluster_indices; // this has only for non-ground points
    cluster_indices = cluster(hash_table, capr);
    std::vector<int> cluster_id;
    most_frequent_value(cluster_indices, cluster_id);

    auto clusterColor = [](int id) -> float
    {
        const float golden = 0.6180339887f;
        float h = fmod((id + 1) * golden, 1.0f);
        return 10.0f + h * 989.0f; // spread across 10-999 range, avoid 0 (unlabeled)
    };

    std::unordered_map<int, float> id_to_intensity;
    if (debug)
    {
        for (int j = 0; j < cluster_id.size(); ++j)
        {
            id_to_intensity[cluster_id[j]] = clusterColor(j + 1);
        }
    }

    for (int i = 0; i < (int)cluster_indices.size(); ++i)
    {
        const int &cloud_idx = original_indices_[i]; // map to full cloud
        const int &cid = cluster_indices[i];

        cluster_to_indices[cid].push_back(cloud_idx);

        if (debug)
        {
            auto it = id_to_intensity.find(cluster_indices[i]);
            cloud_gravity_aligned.points[cloud_idx].intensity = (it != id_to_intensity.end()) ? it->second : -100.0f;
        }
    }
}

void CVC::process_with_slices(pcl::PointCloud<PointType> &cloud_gravity_aligned, bool debug, float z_slice_size)
{
    z_slice_size_ = z_slice_size;

    if (z_slice_size_ <= 0.)
    {
        std::cout << "z_slice_size_ is " << z_slice_size_ << ", proceed with normal" << std::endl;
        process(cloud_gravity_aligned, debug);
        return;
    }
    // Reset per frame state
    min_range_ = std::numeric_limits<float>::max();
    max_range_ = std::numeric_limits<float>::lowest();
    length_ = width_ = height_ = 0;
    original_indices_.clear();
    cluster_to_indices.clear();

    // collect ground index
    // for (int i = 0; i < static_cast<int>(cloud_gravity_aligned.points.size()); ++i)
    // {
    //     if (cloud_gravity_aligned.points[i].intensity > -1.f)
    //         cluster_to_indices[0].push_back(i);
    // }

    // Z-slice mode
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    for (int i = 0; i < static_cast<int>(cloud_gravity_aligned.points.size()); ++i)
    {
        const auto &pt = cloud_gravity_aligned.points[i];
        if (pt.intensity > -1.f)
        {
            cluster_to_indices[0].push_back(i);
            continue; // skip ground
        }

        // if (pt.intensity > -1.f)
        //     continue; // skip ground

        if (pt.z > max_height_above_sensor)
        {
            cloud_gravity_aligned.points[i].intensity = -100;
            continue;
        }
        z_min = std::min(z_min, pt.z);
        z_max = std::max(z_max, pt.z);
    }

    // int num_slices = static_cast<int>(std::ceil((z_max - z_min) / z_slice_size_));

    // fixed grid boundaries
    // z_min = -2;
    // z_max = 6.0;
    int slice_min = static_cast<int>(std::floor(z_min / z_slice_size_));
    int slice_max = static_cast<int>(std::floor(z_max / z_slice_size_));
    int num_slices = slice_max - slice_min + 1;

    std::vector<std::vector<int>> slice_point_indices(num_slices);
    // std::cout << "Have num_slices:" << num_slices << std::endl;
    for (int i = 0; i < static_cast<int>(cloud_gravity_aligned.points.size()); ++i)
    {
        const auto &pt = cloud_gravity_aligned.points[i];
        if (pt.intensity > -1.f)
            continue; // ground already handled

        if (pt.z > max_height_above_sensor)
            continue;

        int s = static_cast<int>((pt.z - z_min) / z_slice_size_);
        // int s = static_cast<int>(std::floor(pt.z / z_slice_size_)) - slice_min; // Absolute grid index, offset  slice_min -> index 0
        s = std::max(0, std::min(s, num_slices - 1)); // for edge cases limit cases

        slice_point_indices[s].push_back(i);
    }

    // Process each slice independently
    int global_cluster_offset = 0;
    for (int s = 0; s < num_slices; ++s)
    {
        const auto &indices = slice_point_indices[s];
        if (indices.empty())
            continue;

        // Reset CVC state for this slice
        min_range_ = std::numeric_limits<float>::max();
        max_range_ = std::numeric_limits<float>::lowest();
        length_ = width_ = height_ = 0;
        original_indices_.clear();

        std::vector<PointAPR> capr;
        calculateAPR_with_indices(cloud_gravity_aligned, indices, capr);

        // sub-cloud from the slice indices
        // pcl::PointCloud<PointType> sub_cloud;
        // sub_cloud.points.reserve(indices.size());
        // for (int idx : indices)
        //     sub_cloud.points.push_back(cloud_gravity_aligned.points[idx]);

        // calculateAPR(sub_cloud, capr);

        std::unordered_map<int, Voxel> hash_table;
        hash_table.reserve(capr.size());
        build_hash_table(capr, hash_table);

        std::vector<int> cluster_indices = cluster(hash_table, capr);

        std::vector<int> cluster_id;
        most_frequent_value(cluster_indices, cluster_id);

        std::unordered_set<int> valid_clusters(cluster_id.begin(), cluster_id.end());

        // Find the local max cluster id
        int local_max_id = 0;
        for (int ci : cluster_indices)
            local_max_id = std::max(local_max_id, ci);

        auto clusterColor = [](int id) -> float
        {
            const float golden = 0.6180339887f;
            float h = std::fmod((id + 1) * golden, 1.0f);
            return 10.0f + h * 989.0f;
        };

        std::unordered_map<int, float> id_to_intensity;
        if (debug)
        {
            for (int j = 0; j < static_cast<int>(cluster_id.size()); ++j)
                id_to_intensity[cluster_id[j]] = clusterColor(global_cluster_offset + j + 1);
        }

        // Remap sub-cloud local indices -> full cloud indices
        for (int i = 0; i < static_cast<int>(cluster_indices.size()); ++i)
        {
            const int &local_cid = cluster_indices[i];
            const int &full_cloud_idx = indices[original_indices_[i]];
            // if (valid_clusters.count(local_cid) == 0) continue;
            if (valid_clusters.count(local_cid) == 0)
            {
                if (debug)
                    cloud_gravity_aligned.points[full_cloud_idx].intensity = -100.0f;
                continue;
            }

            int global_cid = local_cid + global_cluster_offset;

            cluster_to_indices[global_cid].push_back(full_cloud_idx);

            if (debug)
            {
                auto it = id_to_intensity.find(local_cid);
                cloud_gravity_aligned.points[full_cloud_idx].intensity =
                    (it != id_to_intensity.end()) ? it->second : -100.0f;
            }
        }

        global_cluster_offset += local_max_id + 1;
    }
}

void CVC::calculateAPR_with_indices(pcl::PointCloud<PointType> &cloud_IN, const std::vector<int> &indices, std::vector<PointAPR> &vapr)
{
    vapr.clear();
    vapr.reserve(cloud_IN.points.size() / 2); // rough estimate
    float min_elev = 1e9;
    float max_elev = -1e9;
    // for (int idx : indices)
    for (int local_idx = 0; local_idx < indices.size(); ++local_idx)
    {
        int idx = indices[local_idx];
        const auto &pt = cloud_IN.points[idx];
        if (pt.intensity > -1.)
        {
            cluster_to_indices[0].push_back(idx); // ground points
            continue;                             // ground point
        }

        if (pt.z > max_height_above_sensor) // skip these points
        {
            cloud_IN.points[idx].intensity = -100;
            continue;
        }

        original_indices_.push_back(local_idx);

        PointAPR par;
        par.polar_angle = Polar_angle_cal(pt.x, pt.y);
        par.range = sqrt(pt.x * pt.x + pt.y * pt.y);
        par.azimuth = (float)atan2(pt.z, par.range); // elevation

        if (par.range < min_range_)
        {
            min_range_ = par.range;
        }
        if (par.range > max_range_)
        {
            max_range_ = par.range;
        }
        min_elev = std::min(min_elev, par.azimuth); // radians
        max_elev = std::max(max_elev, par.azimuth); // radians

        vapr.push_back(par);
    }

    min_azimuth_ = min_elev - margin;
    max_azimuth_ = max_elev + margin;

    length_ = int((max_range_ - min_range_) / deltaR_) + 1;
    width_ = round(360 / deltaP_);
    height_ = int(((max_azimuth_ - min_azimuth_) * rad2deg) / deltaA_) + 1;
}

void CVC::calculateAPR(pcl::PointCloud<PointType> &cloud_IN, std::vector<PointAPR> &vapr)
{
    vapr.clear();
    vapr.reserve(cloud_IN.points.size() / 2); // rough estimate
    float min_elev = 1e9;
    float max_elev = -1e9;
    for (int i = 0; i < cloud_IN.points.size(); ++i)
    {
        const auto &pt = cloud_IN.points[i];
        if (pt.intensity > -1.)
        {
            cluster_to_indices[0].push_back(i); // ground points
            continue;                           // ground point
        }

        if (pt.z > max_height_above_sensor) // skip these points
        {
            cloud_IN.points[i].intensity = -100;
            continue;
        }

        original_indices_.push_back(i);
        PointAPR par;
        par.polar_angle = Polar_angle_cal(pt.x, pt.y);
        par.range = sqrt(pt.x * pt.x + pt.y * pt.y);
        par.azimuth = (float)atan2(pt.z, par.range); // elevation

        if (par.range < min_range_)
        {
            min_range_ = par.range;
        }
        if (par.range > max_range_)
        {
            max_range_ = par.range;
        }

        min_elev = std::min(min_elev, par.azimuth); // radians
        max_elev = std::max(max_elev, par.azimuth); // radians

        vapr.push_back(par);
    }

    min_azimuth_ = min_elev - margin;
    max_azimuth_ = max_elev + margin;

    length_ = int((max_range_ - min_range_) / deltaR_) + 1;
    width_ = round(360 / deltaP_);
    height_ = int(((max_azimuth_ - min_azimuth_) * rad2deg) / deltaA_) + 1;
}

void CVC::build_hash_table(const std::vector<PointAPR> &vapr, std::unordered_map<int, Voxel> &map_out)
{
    const float inv_deltaA = 1.0f / deltaA_;
    const float inv_deltaP = 1.0f / deltaP_;
    const float inv_deltaR = 1.0f / deltaR_;

    for (int i = 0; i < vapr.size(); ++i)
    {
        int azimuth_index = int(((vapr[i].azimuth - min_azimuth_) * rad2deg) * inv_deltaA);
        int polar_index = int(vapr[i].polar_angle * rad2deg * inv_deltaP);
        int range_index = int((vapr[i].range - min_range_) * inv_deltaR);

        int voxel_index = (polar_index * (length_) + range_index) + azimuth_index * (length_) * (width_);
        std::unordered_map<int, Voxel>::iterator it_find;
        it_find = map_out.find(voxel_index);
        if (it_find != map_out.end())
        {
            it_find->second.index.push_back(i);
        }
        else
        {
            Voxel vox;
            vox.haspoint = true;
            vox.index.push_back(i);
            vox.index.swap(vox.index);
            map_out.insert(std::make_pair(voxel_index, vox));
        }
    }
}

void CVC::find_neighbors(int polar, int range, int azimuth, std::vector<int> &neighborindex)
{
    for (int z = azimuth - 1; z <= azimuth + 1; z++)
    {
        if (z < 0 || z > (height_ - 1))
        {
            continue;
        }

        for (int y = range - 1; y <= range + 1; y++)
        {
            if (y < 0 || y > (length_ - 1))
            {
                continue;
            }

            for (int x = polar - 1; x <= polar + 1; x++)
            {
                int px = x;
                if (x < 0)
                {
                    px = width_ - 1;
                }
                if (x > (width_ - 1))
                {
                    px = 0;
                }
                neighborindex.push_back((px * (length_) + y) + z * (length_) * (width_));
            }
        }
    }
}

bool CVC::most_frequent_value(std::vector<int> &values, std::vector<int> &cluster_index)
{
    std::unordered_map<int, int> histcounts;
    for (int i = 0; i < values.size(); i++)
    {
        if (histcounts.find(values[i]) == histcounts.end())
        {
            histcounts[values[i]] = 1;
        }
        else
        {
            histcounts[values[i]] += 1;
        }
    }

    // std::vector<std::pair<int, int>> tr(histcounts.begin(), histcounts.end());
    // sort(tr.begin(), tr.end(), compare_cluster);
    // for (int i = 0; i < tr.size(); ++i)
    // {
    //     if (tr[i].second > min_points_) // min points
    //     {
    //         cluster_index.push_back(tr[i].first);
    //     }
    // }

    for (const auto &kv : histcounts)
    {
        if (kv.second > min_points_)
            cluster_index.push_back(kv.first);
    }

    return true;
}

class UnionFind
{
public:
    UnionFind() = default;

    explicit UnionFind(int n)
        : parent(n), rank(n, 0)
    {
        for (int i = 0; i < n; ++i)
            parent[i] = i;
    }

    void reset(int n)
    {
        parent.resize(n);
        rank.assign(n, 0);
        for (int i = 0; i < n; ++i)
            parent[i] = i;
    }

    int find(int x)
    {
        if (parent[x] != x)
            parent[x] = find(parent[x]); // path compression
        return parent[x];
    }

    void unite(int a, int b)
    {
        a = find(a);
        b = find(b);

        if (a == b)
            return;

        if (rank[a] < rank[b])
            std::swap(a, b);

        parent[b] = a;

        if (rank[a] == rank[b])
            rank[a]++;
    }

private:
    std::vector<int> parent;
    std::vector<int> rank;
};

std::vector<int> CVC::cluster(std::unordered_map<int, Voxel> &map_in, const std::vector<PointAPR> &vapr)
{
    int n = vapr.size();

    std::vector<int> cluster_indices(n, -1);

    UnionFind uf(n + 10); // safe upper bound

    int current_cluster = 0;

    std::vector<int> neighborid;
    std::vector<int> neighbors;

    neighborid.reserve(27);
    neighbors.reserve(128);

    for (int i = 0; i < n; ++i)
    {
        if (cluster_indices[i] != -1)
            continue;

        int azimuth_index = int((vapr[i].azimuth - min_azimuth_) * rad2deg / deltaA_);
        int polar_index = int(vapr[i].polar_angle * rad2deg / deltaP_);
        int range_index = int((vapr[i].range - min_range_) / deltaR_);

        int voxel_index =
            (polar_index * length_ + range_index) + azimuth_index * length_ * width_;

        neighbors.clear();
        neighborid.clear();

        auto it_find = map_in.find(voxel_index);

        if (it_find != map_in.end())
        {
            find_neighbors(polar_index, range_index, azimuth_index, neighborid);

            for (int k = 0; k < (int)neighborid.size(); ++k)
            {
                auto it = map_in.find(neighborid[k]);

                if (it == map_in.end())
                    continue;

                for (int j = 0; j < (int)it->second.index.size(); ++j)
                {
                    neighbors.push_back(it->second.index[j]);
                }
            }
        }

        // union step - mergeClusters
        for (int nb : neighbors)
        {
            if (cluster_indices[nb] == -1)
                continue;

            uf.unite(i, nb);
        }

        // still unassigned - new cluster
        if (cluster_indices[i] == -1)
        {
            cluster_indices[i] = current_cluster;
            uf.unite(i, i);
            current_cluster++;

            for (int nb : neighbors)
            {
                cluster_indices[nb] = cluster_indices[i];
                uf.unite(i, nb);
            }
        }
    }

    // compress labels
    for (int i = 0; i < n; ++i)
    {
        if (cluster_indices[i] != -1)
            cluster_indices[i] = uf.find(i);
    }

    return cluster_indices;
}

std::vector<int> CVC::cluster_old(std::unordered_map<int, Voxel> &map_in, const std::vector<PointAPR> &vapr)
{
    int current_cluster = 0; // 1; // start from 1, zero is ground
    std::vector<int> cluster_indices = std::vector<int>(vapr.size(), -1);

    for (int i = 0; i < vapr.size(); ++i)
    {
        if (cluster_indices[i] != -1) // has label already
            continue;

        int azimuth_index = int((vapr[i].azimuth - min_azimuth_) * rad2deg / deltaA_);
        int polar_index = int(vapr[i].polar_angle * rad2deg / deltaP_);
        int range_index = int((vapr[i].range - min_range_) / deltaR_);
        int voxel_index = (polar_index * (length_) + range_index) + azimuth_index * (length_) * (width_);

        std::unordered_map<int, Voxel>::iterator it_find;
        std::unordered_map<int, Voxel>::iterator it_find2;

        it_find = map_in.find(voxel_index);
        std::vector<int> neightbors;

        if (it_find != map_in.end())
        {
            std::vector<int> neighborid;
            find_neighbors(polar_index, range_index, azimuth_index, neighborid);
            for (int k = 0; k < neighborid.size(); ++k)
            {
                it_find2 = map_in.find(neighborid[k]);
                if (it_find2 != map_in.end())
                {
                    for (int j = 0; j < it_find2->second.index.size(); ++j)
                    {
                        neightbors.push_back(it_find2->second.index[j]);
                    }
                }
            }
        }

        neightbors.swap(neightbors);

        if (neightbors.size() > 0)
        {
            for (int j = 0; j < neightbors.size(); ++j)
            {
                int oc = cluster_indices[i];
                int nc = cluster_indices[neightbors[j]];
                if (oc != -1 && nc != -1)
                {
                    if (oc != nc)
                        mergeClusters(cluster_indices, oc, nc);
                }
                else
                {
                    if (nc != -1)
                    {
                        cluster_indices[i] = nc;
                    }
                    else
                    {
                        if (oc != -1)
                        {
                            cluster_indices[neightbors[j]] = oc;
                        }
                    }
                }
            }
        }

        if (cluster_indices[i] == -1)
        {
            current_cluster++;
            cluster_indices[i] = current_cluster;
            for (int s = 0; s < neightbors.size(); ++s)
            {
                cluster_indices[neightbors[s]] = current_cluster;
            }
        }
    }
    return cluster_indices;
}

void CVC::mergeClusters(std::vector<int> &cluster_indices, int idx1, int idx2)
{
    for (int i = 0; i < cluster_indices.size(); i++)
    {
        if (cluster_indices[i] == idx1)
        {
            cluster_indices[i] = idx2;
        }
    }
}

// tree detection stuff-----------------------------------------------------------------------------------------------------

PCAResult TreeDetector::computePCA(const PointCloud::Ptr &cloud, const std::vector<int> &indices)
{
    PCAResult result;
    result.centroid.setZero();

    for (int idx : indices)
    {
        const auto &p = cloud->points[idx];
        result.centroid += V3D(p.x, p.y, p.z);
    }

    result.centroid /= indices.size();

    M3D cov = M3D::Zero();
    for (int idx : indices)
    {
        const auto &p = cloud->points[idx];
        V3D d(
            p.x,
            p.y,
            p.z);

        d -= result.centroid;
        cov += d * d.transpose();
    }

    cov /= std::max(1.0, (double)(indices.size() - 1));

    Eigen::SelfAdjointEigenSolver<M3D> solver(cov);

    // result.eigenvalues = solver.eigenvalues();
    result.eigenvectors = solver.eigenvectors();
    // result.covariance = cov;

    return result;
}

void TreeDetector::extractLinearClusters(PointCloud::Ptr &cloud, const std::unordered_map<int, std::vector<int>> &cluster_to_indices, const M3D &R_gravity_inv)
{
    valid_clusters.clear();
    valid_clusters.reserve(cluster_to_indices.size());

    const double maxWidth = 2.0 * treeDetectionParam_.maxRadiusTree_;

    for (const auto &[cluster_id, indices] : cluster_to_indices)
    {
        // Not enough points -------------------------------------------------------
        if (indices.size() < treeDetectionParam_.minNumPointsTree_)
            continue;

        V3D min_pt(std::numeric_limits<double>::max(),
                   std::numeric_limits<double>::max(),
                   std::numeric_limits<double>::max());
        V3D max_pt(-std::numeric_limits<double>::max(),
                   -std::numeric_limits<double>::max(),
                   -std::numeric_limits<double>::max());

        PointCloud::Ptr slice(new PointCloud);
        slice->points.reserve(indices.size());

        for (const int idx : indices)
        {
            const auto &p = cloud->points[idx];

            if (p.x < min_pt.x())
                min_pt.x() = p.x;
            if (p.y < min_pt.y())
                min_pt.y() = p.y;
            if (p.z < min_pt.z())
                min_pt.z() = p.z;
            if (p.x > max_pt.x())
                max_pt.x() = p.x;
            if (p.y > max_pt.y())
                max_pt.y() = p.y;
            if (p.z > max_pt.z())
                max_pt.z() = p.z;

            slice->points.push_back(p);
        }

        if (min_pt.z() < treeDetectionParam_.min_z_tree) // to low on ground
            continue;

        // basic geometry check -------------------------------------------------------
        const double height = max_pt.z() - min_pt.z();
        const double width = max_pt.x() - min_pt.x();
        const double depth = max_pt.y() - min_pt.y();

        if (height < treeDetectionParam_.minHeightTree_)
            continue;

        if (std::max(width, depth) > maxWidth)
            continue;

        // PCA + verticality -------------------------------------------------------
        PCAResult pca = computePCA(cloud, indices);

        V3D axis = pca.eigenvectors.col(2).normalized(); // axis is the cylinder direction

        // if (axis.z() < 0) //in case the orientation flips
        //     axis *= -1.0;

        double vertical = std::abs(axis.dot(V3D::UnitZ()));

        if (vertical < treeDetectionParam_.minEigenVectorAlignment_)
            continue;

        // Create orthonormal basis for the perpendicular plane
        V3D u, v;
        if (std::abs(axis.dot(V3D::UnitX())) < 0.999)
        {
            u = axis.cross(V3D::UnitX()).normalized();
        }
        else
        {
            u = axis.cross(V3D::UnitY()).normalized();
        }

        v = axis.cross(u).normalized();

        // project slice into 2D plane----------------------------------------
        PointCloud::Ptr proj(new PointCloud);
        proj->reserve(slice->size());

        for (const auto &p : slice->points)
        {
            V3D pt(p.x, p.y, p.z);
            V3D d = pt - pca.centroid;

            double x = d.dot(u);
            double y = d.dot(v);

            PointType q;
            q.x = x;
            q.y = y;
            q.z = 0.0;

            proj->push_back(q);
        }

        // RANSAC circle fit  -------------------------------------------------------
        Eigen::Vector2d c;
        double r, rmse, variance;
        std::vector<int> inlier_indices;
        // bool found_circle = FitCircleRANSAC(slice, c, r, variance, rmse, inlier_indices);
        bool found_circle = FitCircleRANSAC(proj, c, r, variance, rmse, inlier_indices); // pca rotated cloud
        if (!found_circle)
            continue;

        // if (pca.eigenvalues(2) > 2 * pca.eigenvalues(1)) //if linear enough
        {
            TreeCluster tree;
            tree.id = cluster_id;
            tree.indices = indices;

            // Remap slice-local indices back to original cloud indices
            tree.inlier_indices.reserve(inlier_indices.size());
            for (int local_idx : inlier_indices)
            {
                tree.inlier_indices.push_back(indices[local_idx]);

                // const auto &ps = slice->points[local_idx];
                // const auto &po = cloud->points[indices[local_idx]];
                // assert(std::abs(ps.x - po.x) < 1e-6 && std::abs(ps.y - po.y) < 1e-6);
            }

    
            tree.centroid = R_gravity_inv * pca.centroid;
            tree.axis = R_gravity_inv * axis;
            // tree.eigenvalues = pca.eigenvalues;
            tree.min_pt = R_gravity_inv * min_pt;
            tree.max_pt = R_gravity_inv * max_pt;
            // tree.covariance = R_gravity_inv * pca.covariance * R_gravity_inv.transpose();
            tree.height = height;
            tree.verticality = vertical;
            // tree.dimensions = V3D(width, depth, height); ;//R_gravity_inv * V3D(width, depth, height);
            tree.circle_radius = r;
            tree.circle_variance = variance;

            V3D axis_point = pca.centroid + c.x() * u + c.y() * v; // in gravity frame
            tree.axis_point = R_gravity_inv * axis_point;          // back to lidar
            tree.circle_center = tree.axis_point.head<2>();

            tree.circle_rmse = rmse;

            tree.u = R_gravity_inv * u;
            tree.v = R_gravity_inv * v;
            // tree.R_cylinder.col(0) = tree.u;
            // tree.R_cylinder.col(1) = tree.v;
            // tree.R_cylinder.col(2) = tree.axis;

            if (false) //to save some normals for the point cloud - test for visualization 
            {
                for (int local_idx : inlier_indices)
                {
                    auto &po = cloud->points[indices[local_idx]];
                    V3D p(po.x, po.y, po.z); //lidar in gravity frame
                    V3D d = p - axis_point; //vector from axis point to p
                    double t = d.dot(axis); 
                    V3D p_axis = axis_point + t * axis; 

                    V3D n = p - p_axis; 

                    double norm = n.norm();
                    // std::cout<<"Add norm to this point, n:"<<n.transpose()<<std::endl;
                    //if (norm > 1e-6)
                    //{
                        //n /= norm;
                        //n = R_gravity_inv * n; //normal in lidar frame

                        // po.has_normal = 1; //1 means has normal
                        // po.nx = n.x();
                        // po.ny = n.y();
                        // po.nz = n.z();
                        // po.var = variance;
                    //}
                }
            }

            // tree.good_circle = found_circle;
            valid_clusters.push_back(std::move(tree));
        }
    }
}

bool TreeDetector::FitCircleRANSAC(PointCloud::Ptr slice, Eigen::Vector2d &center, double &radius, double &variance, double &rmse, std::vector<int> &inlier_indices)
{
    // if (!slice || slice->empty())
    //     return false;

    if (slice->size() < 10)
        return false;

    pcl::SACSegmentation<PointType> seg;

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_CIRCLE2D);

    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(treeDetectionParam_.RANSAC_DistanceThreshold); // 5cm
    seg.setRadiusLimits(treeDetectionParam_.minRadiusTree_, treeDetectionParam_.maxRadiusTree_);
    seg.setInputCloud(slice);

    // seg.setMaxIterations(100); //Added this now 

    pcl::ModelCoefficients coeff;
    pcl::PointIndices inliers;

    seg.segment(inliers, coeff);

    if (inliers.indices.empty() || coeff.values.size() < 3)
    {
        // ROS_ERROR("[TreeDetector] RANSAC circle fit found no model (cloud size: %zu)", slice->size());
        // std::cout<<"Press enter..."<<std::endl;
        // std::cin.get();
        return false;
    }

    // if (inliers.indices.size() < 15)
    const double inlier_ratio = static_cast<double>(inliers.indices.size()) / static_cast<double>(slice->size());
    if (inlier_ratio < 0.8) // todo, take this threshold from the config files
        return false;

    // coeff-values (center_x, center_y, radius)
    radius = coeff.values[2];
    if (radius < treeDetectionParam_.minRadiusTree_ || radius > treeDetectionParam_.maxRadiusTree_) // REDUNDANT HERE IF WE HAVE ABOVE
        return false;

    center.x() = coeff.values[0];
    center.y() = coeff.values[1];

    inlier_indices = inliers.indices;

    //-----------------------------------------------

    double sum_sq = 0.0;
    for (int idx : inliers.indices)
    {
        const auto &p = slice->points[idx];
        double dx = p.x - center.x();
        double dy = p.y - center.y();
        double r = std::sqrt(dx * dx + dy * dy);
        double res = r - radius;
        sum_sq += res * res;
    }

    const int N = inliers.indices.size();

    variance = sum_sq / std::max(1, N - 3);
    rmse = std::sqrt(variance);

    // std::cout<<"treeDetectionParam_.max_circle_rmse:"<<treeDetectionParam_.max_circle_rmse<<std::endl;

    if (rmse > treeDetectionParam_.max_circle_rmse)
        return false;

    return true;
}

void TreeDetector::publishClusterBoxes(ros::Publisher &marker_pub_, ros::Publisher &marker_pub_2,
                                       const std::vector<TreeCluster> &valid_trees,
                                       const Sophus::SE3 &global_pose,
                                       const double &lidar_end_time, const M3D &R_gravity_align)
{
    visualization_msgs::MarkerArray marker_array, marker_array2;

    visualization_msgs::Marker delete_all;
    delete_all.action = visualization_msgs::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);
    marker_array2.markers.push_back(delete_all);

    M3D R_global = global_pose.so3().matrix();
    M3D R_gravity_inv = R_gravity_align.transpose();

    auto addAxis = [&](const V3D &origin, const V3D &dir, float r, float g, float b, int id)
    {
        visualization_msgs::Marker m;

        m.header.frame_id = "world";
        m.header.stamp = ros::Time().fromSec(lidar_end_time);

        m.ns = "tree_frame";
        m.id = id;

        m.type = visualization_msgs::Marker::LINE_LIST;
        m.action = visualization_msgs::Marker::ADD;

        m.pose.position.x = 0.0;
        m.pose.position.y = 0.0;
        m.pose.position.z = 0.0;

        m.pose.orientation.x = 0.0;
        m.pose.orientation.y = 0.0;
        m.pose.orientation.z = 0.0;
        m.pose.orientation.w = 1.0;

        m.scale.x = 0.05;

        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = 1.0;

        geometry_msgs::Point p0, p1;

        p0.x = origin.x();
        p0.y = origin.y();
        p0.z = origin.z();

        V3D end = origin + dir;

        p1.x = end.x();
        p1.y = end.y();
        p1.z = end.z();

        m.points.push_back(p0);
        m.points.push_back(p1);

        marker_array2.markers.push_back(m);
    };

    for (int i = 0; i < (int)valid_trees.size(); ++i)
    {
        const auto &tree = valid_trees[i];

        V3D centroid_world = global_pose * tree.centroid;

        // Cylinder marker
        visualization_msgs::Marker box;
        box.header.frame_id = "world";
        box.header.stamp = ros::Time().fromSec(lidar_end_time);
        box.ns = "cluster_boxes";
        box.id = i;
        box.type = visualization_msgs::Marker::CYLINDER;
        box.action = visualization_msgs::Marker::ADD;

        box.pose.position.x = centroid_world.x();
        box.pose.position.y = centroid_world.y();
        box.pose.position.z = centroid_world.z();

        V3D axis_world = R_global * tree.axis;
        axis_world.normalize();
        Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(
            V3D::UnitZ(), axis_world);
        q.normalize();

        box.pose.orientation.x = q.x();
        box.pose.orientation.y = q.y();
        box.pose.orientation.z = q.z();
        box.pose.orientation.w = q.w();

        double diameter = std::max(tree.circle_radius * 2.0, 0.1);
        double height = std::max(tree.height, 0.1);

        box.scale.x = diameter;
        box.scale.y = diameter;
        box.scale.z = height;

        box.color.r = 1.0f;
        box.color.g = 1.0f;
        box.color.b = 1.0f;
        box.color.a = 1.0f;

        box.lifetime = ros::Duration(0);
        marker_array.markers.push_back(box);

        // if (tree.good_circle)
        {
            visualization_msgs::Marker circle;
            circle.header.frame_id = "world";
            circle.header.stamp = ros::Time().fromSec(lidar_end_time);
            circle.ns = "cluster_circles";
            circle.id = i;
            circle.type = visualization_msgs::Marker::LINE_STRIP;
            circle.action = visualization_msgs::Marker::ADD;

            circle.pose.position.x = 0.0;
            circle.pose.position.y = 0.0;
            circle.pose.position.z = 0.0;
            circle.pose.orientation.w = 1.0;

            circle.scale.x = 0.1; // line width

            circle.color.r = 1.0f;
            circle.color.g = 0.0f;
            circle.color.b = 0.0f;
            circle.color.a = 1.0f;

            circle.lifetime = ros::Duration(0);

            // Approximate circle with N line segments
            const int N = 36;
            // V3D pt_lidar(tree.circle_center.x(),tree.circle_center.y(),tree.centroid.z());
            V3D pt_lidar = tree.axis_point;

            V3D pt_gravity = R_gravity_align * pt_lidar;
            for (int k = 0; k <= N; ++k) // <= N to close the loop
            {
                double angle = 2.0 * M_PI * k / N;
                V3D pt_g(
                    pt_gravity.x() + tree.circle_radius * std::cos(angle),
                    pt_gravity.y() + tree.circle_radius * std::sin(angle),
                    pt_gravity.z()); // draw at centroid height

                V3D pt_world = global_pose * (R_gravity_inv * pt_g);

                geometry_msgs::Point p;
                p.x = pt_world.x();
                p.y = pt_world.y();
                p.z = pt_world.z();
                circle.points.push_back(p);
            }

            marker_array2.markers.push_back(circle);

            //----------------------------------
            // AXIS - LINE
            V3D origin_world = global_pose * tree.axis_point;
            V3D u_world = R_global * tree.u;
            V3D v_world = R_global * tree.v;
            V3D axis_world = R_global * tree.axis;

            double L = std::max(tree.circle_radius * 3.0, 0.5);

            addAxis(origin_world, L * u_world, 1.0, 0.0, 0.0, 10000 + 3 * i + 0);
            addAxis(origin_world, L * v_world, 0.0, 1.0, 0.0, 10000 + 3 * i + 1);
            addAxis(origin_world, L * axis_world, 0.0, 0.0, 1.0, 10000 + 3 * i + 2);
        }
    }

    // std::cout << "publishing " << marker_array.markers.size() - 1 << " tree markers" << std::endl;
    marker_pub_.publish(marker_array);
    marker_pub_2.publish(marker_array2);
}

//--------------------------------------------------------------------------------------------------------

void CylinderHashMap::AddTrees(const std::vector<TreeCluster> &detections,
                               const Sophus::SE3 &T_map_sensor)
{
    for (const auto &tree_local : detections)
    {
        // if (!tree_local.good_circle)
        //     continue;

        TreeCluster tree_global = transformTree(tree_local, T_map_sensor);
        tree_global.indices.clear();
        tree_global.inlier_indices.clear();

        Voxel_key key = xyVoxel(tree_global.axis_point);

        auto it = map_.find(key);

        if (it == map_.end())
        {
            VoxelBucket block(block_capacity_);
            tree_global.map_id = next_map_id_++;
            // tree_global.observation_count = 1;
            block.cylinders.push_back(tree_global);
            map_.emplace(key, std::move(block));
        }
        else
        {
            tree_global.map_id = next_map_id_++;
            // tree_global.observation_count = 1;
            it.value().AddCylinder(tree_global, radius_gate_, z_overlap_gate_);

            // bool added = it.value().AddCylinder(tree_global, radius_gate_, z_overlap_gate_);
            // if(added)
            // {
            //     // std::ofstream foutStat("/home/eugeniu/Desktop/stat_map.txt", std::ios::app);
            //     // foutStat.setf(std::ios::fixed, std::ios::floatfield);
            //     // foutStat.precision(20);
            //     // foutStat << tree_global.map_id << " " << tree_global.circle_variance << " " << tree_global.circle_rmse << std::endl;
            //     // foutStat.close();
            // }
        }
    }

    RemovePointsFarFromLocation(T_map_sensor.translation());
}

std::vector<LandmarkCorrespondence> CylinderHashMap::getCorrespondences(
    const std::vector<TreeCluster> &detections, const Sophus::SE3 &T_map_sensor, double dist_gate, double radius_gate) const
{
    std::vector<LandmarkCorrespondence> correspondences;
    const int search_radius = 1;

    for (const auto &det : detections)
    {
        // if (!det.good_circle)
        //     continue;

        TreeCluster src = transformTree(det, T_map_sensor);
        Voxel_key center = xyVoxel(src.axis_point);

        double best_dist = std::numeric_limits<double>::max();
        const TreeCluster *best = nullptr;

        for (int dx = -search_radius; dx <= search_radius; ++dx)
            for (int dy = -search_radius; dy <= search_radius; ++dy)
            {
                Voxel_key probe(center.x() + dx, center.y() + dy, 0);

                auto it = map_.find(probe);
                if (it == map_.end())
                    continue;

                for (const TreeCluster &entry : it.value().cylinders)
                {
                    double r_diff = std::abs(entry.circle_radius - src.circle_radius);
                    if (r_diff > radius_gate)
                        continue;

                    double dist = (entry.circle_center - src.circle_center).norm();
                    if (dist > dist_gate)
                        continue;

                    bool overlap = abs(entry.axis_point.z() - src.axis_point.z()) < z_overlap_gate_;
                    if (!overlap)
                        continue;

                    if (dist < best_dist)
                    {
                        best_dist = dist;
                        best = &entry;
                    }
                }
            }

        if (best == nullptr)
            continue;

        LandmarkCorrespondence corr;
        corr.src = det;
        corr.tgt = *best;
        // corr.dist = best_dist;
        correspondences.push_back(corr);
    }

    return correspondences;
}

void CylinderHashMap::RemovePointsFarFromLocation(const V3D &origin)
{
    const double max_dist2 = max_range_ * max_range_;

    for (auto it = map_.begin(); it != map_.end();)
    {
        if (it->second.cylinders.empty())
        {
            it = map_.erase(it);
            continue;
        }
        const V3D &pt = it->second.cylinders.front().centroid;
        double dx = pt.x() - origin.x();
        double dy = pt.y() - origin.y();
        if (dx * dx + dy * dy > max_dist2)
            it = map_.erase(it);
        else
            ++it;
    }
}

void CylinderHashMap::VoxelDownsample(const PointCloudXYZI::Ptr &frame,
                                      PointCloudXYZI::Ptr &frame_out,
                                      double voxel_size)
{
    tsl::robin_map<Voxel_key, PointType, VoxelHash> grid;
    grid.reserve(frame->size());
    frame_out->clear();
    for (const auto &point : frame->points)
    {
        Voxel_key voxel(static_cast<int>(std::floor(point.x / voxel_size)),
                        static_cast<int>(std::floor(point.y / voxel_size)),
                        static_cast<int>(std::floor(point.z / voxel_size)));
        if (grid.contains(voxel))
            continue;
        grid.insert({voxel, point});
    }
    frame_out->reserve(grid.size());
    for (const auto &[voxel, point] : grid)
        frame_out->push_back(point);
}

void CylinderHashMap::publishMap(const double &time, const ros::Publisher &marker_pub_trees)
{
    visualization_msgs::MarkerArray ma;

    visualization_msgs::Marker del;
    del.action = visualization_msgs::Marker::DELETEALL;
    del.header.frame_id = "world";
    del.header.stamp = ros::Time().fromSec(time);
    ma.markers.push_back(del);

    int tree_count = 0;

    for (const auto &[key, block] : map_)
    {
        (void)key;
        for (const TreeCluster &entry : block.cylinders)
        {
            tree_count++;
            const int id = tree_count;
            {
                visualization_msgs::Marker circle;
                circle.header.frame_id = "world";
                circle.header.stamp = ros::Time().fromSec(time);
                circle.ns = "cluster_circles_map";
                circle.id = id;
                circle.type = visualization_msgs::Marker::LINE_STRIP;
                circle.action = visualization_msgs::Marker::ADD;

                circle.pose.orientation.w = 1.0;
                circle.scale.x = 0.09;

                circle.color.r = 0.0f;
                circle.color.g = 1.0f;
                circle.color.b = 0.0f;
                circle.color.a = 1.0f;

                circle.lifetime = ros::Duration(0);

                const int N = 36;
                const V3D &pt_lidar = entry.axis_point;
                for (int i = 0; i <= N; ++i)
                {
                    double angle = 2.0 * M_PI * i / N;
                    geometry_msgs::Point p;
                    p.x = pt_lidar.x() + entry.circle_radius * std::cos(angle);
                    p.y = pt_lidar.y() + entry.circle_radius * std::sin(angle);
                    p.z = pt_lidar.z();
                    circle.points.push_back(p);
                }

                ma.markers.push_back(circle);
            }

            if (false)
            {
                visualization_msgs::Marker stem;
                stem.header.frame_id = "world";
                stem.header.stamp = ros::Time().fromSec(time);
                stem.ns = "cluster_stems_map";
                stem.id = id;
                stem.type = visualization_msgs::Marker::LINE_STRIP;
                stem.action = visualization_msgs::Marker::ADD;

                stem.pose.orientation.w = 1.0;
                stem.scale.x = 0.03;

                stem.color.r = 0.0f;
                stem.color.g = 0.8f;
                stem.color.b = 0.4f;
                stem.color.a = 0.6f;

                stem.lifetime = ros::Duration(0);

                geometry_msgs::Point bot, top;
                bot.x = top.x = entry.axis_point.x();
                bot.y = top.y = entry.axis_point.y();
                bot.z = entry.min_pt.z();
                top.z = entry.max_pt.z();
                stem.points.push_back(bot);
                stem.points.push_back(top);

                ma.markers.push_back(stem);
            }

            // Text label: id + observation count
            if (false)
            {
                visualization_msgs::Marker m;
                m.header.frame_id = "world";
                m.header.stamp = ros::Time().fromSec(time);
                m.ns = "labels";
                m.id = entry.map_id;
                m.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
                m.action = visualization_msgs::Marker::ADD;

                m.pose.position.x = entry.centroid.x();
                m.pose.position.y = entry.centroid.y();
                m.pose.position.z = entry.centroid.z() + entry.height + 0.3;
                m.pose.orientation.w = 1.0;

                m.scale.z = 0.25; // text height
                m.color.r = m.color.g = m.color.b = 1.0f;
                m.color.a = 1.0f;

                m.text = "T" + std::to_string(entry.map_id) + " (var=" + std::to_string(entry.circle_variance) + ", r=" + std::to_string(entry.circle_radius).substr(0, 4) + "m)";

                m.lifetime = ros::Duration(0);
                ma.markers.push_back(m);
            }
        }
    }

    std::cout << "Tree map has " << tree_count << " trees in "
              << map_.size() << " voxels" << std::endl;

    marker_pub_trees.publish(ma);
}

#ifdef old_tree_map

// TreeHashMap stuff
void TreeHashMap::AddTrees(const std::vector<TreeCluster> &detections, const Sophus::SE3 &T_map_sensor)
{
    std::cout << "\n TreeHashMap AddTrees detections:" << detections.size() << std::endl;

    for (const auto &tree_local : detections)
    {
        // if (!tree_local.good_circle)
        //     continue;

        TreeCluster tree_global = transformTree(tree_local, T_map_sensor);
        tree_global.indices.clear();

        // V3D k(tree_global.circle_center.x(), tree_global.circle_center.y(), tree_global.centroid.z());
        V3D k = tree_global.axis_point;

        Voxel_key voxel = pointToVoxel(k);

        auto it = map_.find(voxel);
        if (it == map_.end()) // does not exist yet
        {
            tree_global.map_id = next_map_id_++;
            // tree_global.observation_count = 1;

            map_[voxel] = tree_global;
            continue;
        }

        // break; // fix this later--------------------------------------
        TreeCluster &existing = it.value();

        // FIGURE OUT WHAT TO DO IF IT EXISTS ALREADY ---------------------------------------------------

        // double radius_diff = std::fabs(existing.circle_radius - tree_global.circle_radius);
        // double center_diff = (existing.circle_center - tree_global.circle_center).norm();

        // if (radius_diff < radius_threshold_ && center_diff < center_threshold_)
        if (existing.verticality < tree_global.verticality || existing.circle_rmse > tree_global.circle_rmse)
        {
            map_.erase(it);            // remove existing
            map_[voxel] = tree_global; // add new one
        }
        else // exists, but worse fitting
        {
            // maybe combine them or do something
        }
    }

    RemovePointsFarFromLocation(T_map_sensor.translation());
}

std::vector<LandmarkCorrespondence> TreeHashMap::getCorrespondences(const std::vector<TreeCluster> &detections, const Sophus::SE3 &T_map_sensor, double dist_gate, double radius_gate)
{
    std::vector<LandmarkCorrespondence> correspondences;

    const int search_radius = 1; // static_cast<int>(std::ceil(dist_gate / voxel_size_));

    for (const auto &det : detections)
    {
        // if (!det.good_circle)
        //     continue;

        TreeCluster src = transformTree(det, T_map_sensor);

        V3D k = src.axis_point;

        Voxel_key center_voxel = pointToVoxel(k);

        double best_dist = std::numeric_limits<double>::max();
        const TreeCluster *best = nullptr;

        for (int dx = -search_radius; dx <= search_radius; ++dx)
            for (int dy = -search_radius; dy <= search_radius; ++dy)
                for (int dz = -1; dz <= 1; ++dz) // narrow Z: just adjacent bins
                {
                    Voxel_key probe(center_voxel.x() + dx,
                                    center_voxel.y() + dy,
                                    center_voxel.z() + dz);

                    auto it = map_.find(probe);
                    if (it == map_.end())
                        continue;

                    const TreeCluster &entry = it.value();

                    // radius check
                    double r_diff = std::abs(entry.circle_radius - src.circle_radius);
                    if (r_diff > radius_gate)
                        continue;

                    // circle center check
                    double dist = (entry.circle_center - src.circle_center).norm();
                    if (dist > dist_gate)
                        continue;

                    if (dist < best_dist)
                    {
                        best_dist = dist;
                        best = &entry;
                    }
                }

        if (best == nullptr)
            continue;

        // Ambiguity rejection: best must be clearly closer than second best
        // const double ambiguity_ratio = 0.7;
        // if (second_dist < std::numeric_limits<double>::max() &&
        //     (best_dist / second_dist) > ambiguity_ratio)
        //     continue;

        LandmarkCorrespondence corr;
        corr.src = det;
        corr.tgt = *best;
        // corr.dist = best_dist;

        correspondences.push_back(corr);
    }

    return correspondences;
}

void TreeHashMap::RemovePointsFarFromLocation(const V3D &origin)
{
    const double max_distance2 = 100 * 100;
    for (auto it = map_.begin(); it != map_.end();)
    {
        const auto &pt = it->second.centroid;
        const double dx = pt.x() - origin.x();
        const double dy = pt.y() - origin.y();

        const double dist2 = dx * dx + dy * dy; // + dz * dz;

        if (dist2 > max_distance2)
        {
            it = map_.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

#endif
//---------------------------------------------------------------------------------------------------------