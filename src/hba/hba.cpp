#include "hba/hba.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <tsl/robin_map.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <unordered_set>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace hba
{
    namespace fs = std::filesystem;

    namespace
    {
        using Points = std::vector<V3D>;
        using VoxelKey = Eigen::Vector3i;

        struct VoxelKeyHash
        {
            std::size_t operator()(const VoxelKey &v) const noexcept
            {
                return (static_cast<std::size_t>(v.x()) * 73856093u) ^
                       (static_cast<std::size_t>(v.y()) * 19349669u) ^
                       (static_cast<std::size_t>(v.z()) * 83492791u);
            }
        };

        inline VoxelKey voxelKey(const V3D &p, double size)
        {
            return (p / size).array().floor().cast<int>();
        }


        
        Points loadPoints(const std::string &path)
        {
            pcl::PointCloud<pcl::PointXYZ> cloud;
            if (pcl::io::loadPCDFile(path, cloud) != 0)
                throw std::runtime_error("Cannot read " + path);

            Points points;
            points.reserve(cloud.size());
            for (const auto &p : cloud.points)
                if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
                    points.emplace_back(p.x, p.y, p.z);
            return points;
        }

        void savePoints(const std::string &path, const Points &points)
        {
            pcl::PointCloud<pcl::PointXYZ> cloud;
            cloud.reserve(points.size());
            for (const auto &p : points)
                cloud.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
            cloud.width = static_cast<std::uint32_t>(cloud.size());
            cloud.height = 1;
            cloud.is_dense = true;
            fs::create_directories(fs::path(path).parent_path());
            if (pcl::io::savePCDFileBinary(path, cloud) != 0)
                throw std::runtime_error("Cannot write " + path);
        }

        // Voxel grid filte  ---> keeps the first point or centroid.
        class VoxelGrid
        {
        public:
            VoxelGrid(double leaf, bool centroid) : leaf_(leaf), centroid_(centroid) {}

            void add(const V3D &p)
            {
                auto [it, inserted] = cells_.try_emplace(voxelKey(p, leaf_), Cell{p, 1});
                if (!inserted && centroid_)
                {
                    it.value().sum += p;
                    ++it.value().count;
                }
            }

            Points points() const
            {
                Points out;
                out.reserve(cells_.size());
                for (const auto &[key, cell] : cells_)
                    out.push_back(cell.sum / cell.count);
                return out;
            }

        private:
            struct Cell
            {
                V3D sum;
                int count;
            };
            double leaf_;
            bool centroid_;
            tsl::robin_map<VoxelKey, Cell, VoxelKeyHash> cells_;
        };

        // All points that fall into one map voxel, grouped by the node they come from.
        struct VoxelCell
        {
            std::vector<std::pair<int, PointGroup>> groups;
            V3D sum_world = V3D::Zero();
            M3D sum_outer_world = M3D::Zero();
            int count = 0;

            void add(int node, const V3D &p_node, const V3D &p_world, int max_per_node)
            {
                if (groups.empty() || groups.back().first != node) 
                    groups.emplace_back(node, PointGroup{});
                PointGroup &group = groups.back().second;
                if (group.count >= max_per_node)
                    return;
                group.add(p_node);
                sum_world += p_world;
                sum_outer_world.noalias() += p_world * p_world.transpose();
                ++count;
            }

            bool isPlane(double max_planarity) const
            {
                const V3D mean = sum_world / count;
                const M3D cov = sum_outer_world / count - mean * mean.transpose();
                const Eigen::SelfAdjointEigenSolver<M3D> eig(cov, Eigen::EigenvaluesOnly);
                const V3D l = eig.eigenvalues().cwiseMax(0.0);
                const double total = l.sum();
                return total > 1e-12 && l(0) / total <= max_planarity;
            }
        };

        //the diagon cov from sigms
        gtsam::SharedNoiseModel diagonal(double sigma_rot, double sigma_trans)
        {
            gtsam::Vector6 s;
            s << sigma_rot, sigma_rot, sigma_rot, sigma_trans, sigma_trans, sigma_trans;
            return gtsam::noiseModel::Diagonal::Sigmas(s);
        }

        //hardoded, to prevent the anchor from moving
        gtsam::SharedNoiseModel anchorNoise() { return diagonal(1e-6, 1e-6); }

        inline gtsam::Key windowKey(std::size_t i) { return gtsam::Symbol('x', i); }
        inline gtsam::Key nodeKey(std::size_t id) { return gtsam::Symbol('h', id); }

        double seconds(std::chrono::steady_clock::time_point since)
        {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
        }

        std::string nodeCloudPath(const Config &config, int level, std::size_t id)
        {
            return (fs::path(config.work_dir) / ("level_" + std::to_string(level)) /
                    ("node_" + std::to_string(id) + ".pcd")).string();
        }

        int threads(const Config &config) { return std::max(1, config.num_threads); }

        //stats
        struct LevelStats
        {
            std::size_t windows = 0, failed = 0, voxels = 0;
            double initial_error = 0.0, final_error = 0.0;

            void add(const WindowResult &r)
            {
                ++windows;
                if (!r.ok)
                {
                    ++failed;
                    return;
                }
                voxels += r.voxels;
                initial_error += r.initial_error;
                final_error += r.final_error;
            }
        };

        // to opt a list of BA windows in parallel. 
        //todo - check the memory overleaf, potential crash
        template <typename OnSolved>
        LevelStats solveWindowsParallel(const std::vector<std::vector<const Node *>> &windows, const LevelParams &params, const Config &config, OnSolved on_solved)
        {
            std::vector<WindowResult> results(windows.size());
            std::vector<std::string> errors(windows.size());

#pragma omp parallel for schedule(dynamic, 1) num_threads(threads(config))
            for (std::int64_t w = 0; w < static_cast<std::int64_t>(windows.size()); ++w)
            {
                const auto &window = windows[static_cast<std::size_t>(w)];
                try
                {
                    //keep the middle as anchor, maybe test the first node as anchor, to be tested
                    results[w] = solveWindow(window, window.size() / 2, params, config);
                    on_solved(static_cast<std::size_t>(w), window, results[w]);
                }
                catch (const std::exception &e)
                {
                    errors[w] = e.what();
                }
            }

            LevelStats stats;
            for (std::size_t w = 0; w < windows.size(); ++w)
            {
                if (!errors[w].empty())
                    throw std::runtime_error("window " + std::to_string(w) + ": " + errors[w]);
                stats.add(results[w]);
            }
            return stats;
        }

        void printStats(const std::string &what, const LevelStats &s, double time)
        {
            std::cout << "  " << what << ": windows=" << s.windows << " (no voxels/failed=" << s.failed
                      << "), voxels=" << s.voxels << ", error " << s.initial_error << " -> " << s.final_error
                      << ", " << time << " s\n";
        }

        // one level of the hierarchy -----------asdasd --------
        std::vector<Node> buildNextLevel(const std::vector<Node> &current, int level, const Config &config,
                                         std::size_t &next_id, std::vector<Edge> &edges)
        {
            const auto start = std::chrono::steady_clock::now();
            const LevelParams params = levelParams(config, level);

            // Sliding windows
            std::vector<std::vector<const Node *>> windows;
            for (std::size_t begin = 0; begin < current.size(); begin += config.stride)
            {
                const std::size_t end = std::min(begin + config.window, current.size());
                std::vector<const Node *> window;
                for (std::size_t i = begin; i < end; ++i)
                    window.push_back(&current[i]);
                windows.push_back(std::move(window));
                if (end == current.size())
                    break;
            }

            fs::create_directories(fs::path(config.work_dir) / ("level_" + std::to_string(level + 1)));
            std::vector<Node> parents(windows.size());
            std::vector<std::vector<Edge>> window_edges(windows.size());
            for (std::size_t w = 0; w < windows.size(); ++w)
            {
                parents[w].id = next_id++;
                parents[w].level = level + 1;
                parents[w].cloud_path = nodeCloudPath(config, level + 1, parents[w].id);
            }

            const LevelStats stats = solveWindowsParallel(
                windows, params, config,
                [&](std::size_t w, const std::vector<const Node *> &window, const WindowResult &result)
                {
                    // The parent frame is fixed middle node of the window. Merge every child into it.
                    const std::size_t anchor = window.size() / 2;
                    Node &parent = parents[w];
                    parent.pose = result.poses[anchor];

                    VoxelGrid grid(params.submap_leaf, params.submap_centroid);
                    for (std::size_t i = 0; i < window.size(); ++i)
                    {
                        const gtsam::Pose3 T_parent_child = parent.pose.between(result.poses[i]);
                        window_edges[w].push_back({parent.id, window[i]->id, T_parent_child, false});

                        const M3D R = T_parent_child.rotation().matrix();
                        const V3D t = T_parent_child.translation();
                        for (const V3D &p : loadPoints(window[i]->cloud_path))
                            grid.add(R * p + t);
                    }
                    savePoints(parent.cloud_path, grid.points());
                });

            for (auto &e : window_edges)
                edges.insert(edges.end(), e.begin(), e.end());

            if (config.verbose)
                printStats("level " + std::to_string(level) + " -> " + std::to_string(level + 1) + " (" +
                               std::to_string(current.size()) + " -> " + std::to_string(parents.size()) +
                               " nodes, voxel " + std::to_string(params.ba_voxel) + ")",
                           stats, seconds(start));
            return parents;
        }


        std::vector<std::vector<std::size_t>> findLoopWindows(const std::vector<Node> &nodes, int level,const Config &config)
        {
            
            const std::size_t min_gap = level == 0 ? 2 * static_cast<std::size_t>(config.window) : 2;
            const double r2 = config.loop_radius * config.loop_radius;

            std::unordered_set<std::uint64_t> covered; // pairs already adjusted together
            const auto pairKey = [](std::size_t a, std::size_t b)
            { return (static_cast<std::uint64_t>(std::min(a, b)) << 32) | std::max(a, b); };

            std::vector<std::vector<std::size_t>> windows;
            for (std::size_t seed = 0; seed < nodes.size(); seed += config.stride)
            {
                const V3D p_seed = nodes[seed].pose.translation();
                std::vector<std::pair<double, std::size_t>> candidates;
                for (std::size_t j = 0; j < nodes.size(); ++j)
                {
                    const std::size_t gap = j > seed ? j - seed : seed - j;
                    const double d2 = (nodes[j].pose.translation() - p_seed).squaredNorm();
                    if (gap >= min_gap && d2 <= r2)
                        candidates.emplace_back(d2, j);
                }
                std::sort(candidates.begin(), candidates.end());

                std::vector<std::size_t> window{seed};
                for (const auto &[d2, j] : candidates)
                {
                    if (window.size() >= static_cast<std::size_t>(config.window))
                        break;
                    if (!covered.count(pairKey(seed, j)))
                        window.push_back(j);
                }
                if (window.size() < 2)
                    continue;

                std::sort(window.begin(), window.end());
                for (std::size_t a = 0; a < window.size(); ++a)
                    for (std::size_t b = a + 1; b < window.size(); ++b)
                        covered.insert(pairKey(window[a], window[b]));
                windows.push_back(std::move(window));

                if (windows.size() >= static_cast<std::size_t>(config.max_loop_windows))
                    break;
            }
            return windows;
        }

        void addLoopEdges(const std::vector<Node> &nodes, int level, const Config &config, std::vector<Edge> &edges)
        {
            const auto start = std::chrono::steady_clock::now();
            const auto index_windows = findLoopWindows(nodes, level, config);
            if (index_windows.empty())
            {
                if (config.verbose)
                    std::cout << "  loops on level " << level << ": none found\n";
                return;
            }

            std::vector<std::vector<const Node *>> windows;
            for (const auto &indices : index_windows)
            {
                std::vector<const Node *> window;
                for (std::size_t i : indices)
                    window.push_back(&nodes[i]);
                windows.push_back(std::move(window));
            }

            std::vector<std::vector<Edge>> window_edges(windows.size());
            const LevelStats stats = solveWindowsParallel(
                windows, levelParams(config, level), config,
                [&](std::size_t w, const std::vector<const Node *> &window, const WindowResult &result)
                {
                    if (!result.ok) // nothing was measured: do not add (identity-like) constraints
                        return;
                    const std::size_t anchor = window.size() / 2;
                    for (std::size_t i = 0; i < window.size(); ++i)
                        if (i != anchor)
                            window_edges[w].push_back({window[anchor]->id, window[i]->id,
                                                       result.poses[anchor].between(result.poses[i]), true});
                });

            std::size_t added = 0;
            for (auto &e : window_edges)
            {
                added += e.size();
                edges.insert(edges.end(), e.begin(), e.end());
            }
            if (config.verbose)
                printStats("loops on level " + std::to_string(level) + " (" + std::to_string(added) + " edges)",
                           stats, seconds(start));
        }

    } 

    void Config::validate() const
    {
        const auto require = [](bool ok, const char *message)
        {
            if (!ok)
                throw std::invalid_argument(std::string("hba::Config: ") + message);
        };
        require(window >= 2, "window must be >= 2");
        require(stride >= 1 && stride <= window, "stride must be in [1, window] (otherwise scans are skipped)");
        require(num_levels >= 0, "num_levels must be >= 0");
        require(ba_voxel > 0 && submap_leaf > 0 && scan_leaf >= 0 && first_point_leaf > 0, "voxel sizes must be > 0");
        require(voxel_scale > 0 && voxel_multiplier > 0, "voxel_scale and voxel_multiplier must be > 0");
        require(max_points_per_voxel_node >= 1, "max_points_per_voxel_node must be >= 1");
        require(min_nodes_per_voxel >= 2, "min_nodes_per_voxel must be >= 2");
        require(max_nodes_per_voxel >= min_nodes_per_voxel, "max_nodes_per_voxel < min_nodes_per_voxel");
        require(plane_sigma > 0 && point_var > 0, "plane_sigma and point_var must be > 0");
        require(!work_dir.empty(), "work_dir is empty");
    }

    LevelParams levelParams(const Config &config, int level)
    {
        const double scale = std::pow(config.voxel_scale, level);
        LevelParams p;
        p.ba_voxel = config.ba_voxel * scale;
        p.max_points_per_voxel_node = config.max_points_per_voxel_node;
        p.min_points_per_voxel = config.min_points_per_voxel;
        p.submap_leaf = config.submap_leaf * scale;
        p.submap_centroid = config.mode == VoxelMode::Cluster;

        if (config.mode == VoxelMode::FirstPoint && level == 0)
        {
            p.ba_voxel = config.first_point_leaf; // one point per scan per map voxel
            p.max_points_per_voxel_node = 1;
            p.min_points_per_voxel = config.first_point_min_points;
        }
        p.ba_voxel *= config.voxel_multiplier;
        return p;
    }

    std::vector<Node> prepareScans(const std::vector<Scan> &scans, const Config &config)
    {
        const auto start = std::chrono::steady_clock::now();
        const double leaf = config.mode == VoxelMode::FirstPoint ? config.first_point_leaf : config.scan_leaf;
        const double min_r2 = config.min_range * config.min_range;
        const double max_r2 = config.max_range * config.max_range;

        fs::create_directories(fs::path(config.work_dir) / "level_0");
        std::vector<Node> nodes(scans.size());
        std::vector<std::string> errors(scans.size());
        std::size_t total_points = 0;

#pragma omp parallel for schedule(dynamic, 4) num_threads(threads(config)) reduction(+ : total_points)
        for (std::int64_t i = 0; i < static_cast<std::int64_t>(scans.size()); ++i)
        {
            try
            {
                VoxelGrid grid(leaf > 0 ? leaf : 1e-3, false); // first point per leaf
                for (const V3D &p : loadPoints(scans[i].cloud_path))
                {
                    const double r2 = p.squaredNorm();
                    if (r2 >= min_r2 && r2 <= max_r2)
                        grid.add(p);
                }
                const Points points = grid.points();
                total_points += points.size();

                nodes[i].id = static_cast<std::size_t>(i);
                nodes[i].level = 0;
                nodes[i].pose = scans[i].pose;
                nodes[i].cloud_path = nodeCloudPath(config, 0, static_cast<std::size_t>(i));
                savePoints(nodes[i].cloud_path, points);
            }
            catch (const std::exception &e)
            {
                errors[i] = e.what();
            }
        }
        for (const auto &e : errors)
            if (!e.empty())
                throw std::runtime_error("prepareScans: " + e);

        if (config.verbose)
            std::cout << "Prepared " << scans.size() << " scans (leaf " << leaf << " m, first point), "
                      << total_points / std::max<std::size_t>(1, scans.size()) << " points/scan, " << seconds(start)
                      << " s\n";
        return nodes;
    }

    WindowResult solveWindow(const std::vector<const Node *> &nodes, std::size_t anchor, const LevelParams &params,
                             const Config &config, VoxelDebug *debug)
    {
        WindowResult result;
        for (const Node *n : nodes)
            result.poses.push_back(n->pose);
        if (nodes.size() < 2)
            return result;

        // Associate points to world voxels using the current poses.
        tsl::robin_map<VoxelKey, VoxelCell, VoxelKeyHash> cells;
        for (std::size_t i = 0; i < nodes.size(); ++i)
        {
            const M3D R = nodes[i]->pose.rotation().matrix();
            const V3D t = nodes[i]->pose.translation();
            for (const V3D &p : loadPoints(nodes[i]->cloud_path))
            {
                const V3D p_world = R * p + t;
                cells[voxelKey(p_world, params.ba_voxel)].add(static_cast<int>(i), p, p_world,
                                                               params.max_points_per_voxel_node);
            }
        }

        // weak chain between consecutive nodes, the anchor fixed
        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initial;
        const auto chain_noise = diagonal(config.odom_sigma_rot, config.odom_sigma_trans);
        //todo here - use the chain noise from the filter estimated covs: 

        for (std::size_t i = 0; i < nodes.size(); ++i)
        {
            initial.insert(windowKey(i), nodes[i]->pose);
            if (i > 0)
                graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
                    windowKey(i - 1), windowKey(i), nodes[i - 1]->pose.between(nodes[i]->pose), chain_noise);
        }
        graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(windowKey(anchor), nodes[anchor]->pose, anchorNoise());

        VoxelPlaneFactor::Params factor_params;
        factor_params.model = config.factor_model;
        factor_params.sigma = config.plane_sigma;
        factor_params.point_var = config.point_var;
        factor_params.huber_k = config.huber_k;
        factor_params.fixed_plane = config.p2plane_fixed_plane;
        std::vector<VoxelPlaneFactor::shared_ptr> factors;
        for (auto &[key, cell] : cells)
        {
            if (cell.groups.size() < static_cast<std::size_t>(config.min_nodes_per_voxel) ||
                cell.count < params.min_points_per_voxel || !cell.isPlane(config.max_planarity))
                continue;

            auto factor = std::make_shared<VoxelPlaneFactor>(factor_params);
            const std::size_t n = cell.groups.size();
            const std::size_t keep = std::min<std::size_t>(n, config.max_nodes_per_voxel);
            for (std::size_t k = 0; k < keep; ++k) // evenly spaced subset when the voxel is seen too often
            {
                const auto &[node, group] = cell.groups[k * n / keep];
                factor->addGroup(windowKey(node), group);
            }
            result.points += factor->numPoints();
            graph.add(factor);
            factors.push_back(std::move(factor));
        }
        cells.clear();
        result.voxels = factors.size();
        if (factors.empty())
            return result; // nothing to align: keep the initial poses

        // Optimize.
        try
        {
            gtsam::Values optimized;
            if (config.use_levenberg)
            {
                gtsam::LevenbergMarquardtParams lm;
                lm.setMaxIterations(config.ba_iterations);
                lm.setRelativeErrorTol(1e-4);
                lm.setAbsoluteErrorTol(1e-6);
                gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, lm);
                result.initial_error = optimizer.error();
                optimized = optimizer.optimize();
                result.final_error = optimizer.error();
                result.iterations = static_cast<int>(optimizer.iterations());
            }
            else
            {
                gtsam::GaussNewtonParams gn;
                gn.setMaxIterations(config.ba_iterations);
                gn.setRelativeErrorTol(1e-4);
                gn.setAbsoluteErrorTol(1e-6);
                gtsam::GaussNewtonOptimizer optimizer(graph, initial, gn);
                result.initial_error = optimizer.error();
                optimized = optimizer.optimize();
                result.final_error = optimizer.error();
                result.iterations = static_cast<int>(optimizer.iterations());
            }

            for (std::size_t i = 0; i < nodes.size(); ++i)
                result.poses[i] = optimized.at<gtsam::Pose3>(windowKey(i));
            result.ok = true;

            if (debug)
            {
                for (std::size_t v = 0; v < factors.size(); ++v)
                {
                    for (const auto &p : factors[v]->groupMeansWorld(optimized))
                    {
                        debug->points.push_back(p);
                        debug->voxel_index.push_back(static_cast<int>(v));
                    }
                    debug->planes.push_back(factors[v]->plane(optimized));
                }
            }
        }
        catch (const std::exception &e) 
        {
            std::cerr << "solveWindow: optimization failed (" << e.what() << "), keeping initial poses\n";
        }
        return result;
    }

    Hierarchy buildHierarchy(const std::vector<Node> &scans, const Config &config)
    {
        Hierarchy hierarchy;
        hierarchy.levels.push_back(scans);
        std::size_t next_id = scans.size();

        for (int level = 0; level < config.num_levels; ++level)
        {
            const std::vector<Node> &current = hierarchy.levels.back();

            if (config.loop_closures && level <= config.loop_max_level)
                addLoopEdges(current, level, config, hierarchy.edges);

            if (current.size() <= static_cast<std::size_t>(config.stop_size))
                break;

            std::vector<Node> next = buildNextLevel(current, level, config, next_id, hierarchy.edges);
            if (next.size() >= current.size())
                break; // no reduction (window too small) stop
            hierarchy.levels.push_back(std::move(next));
        }


        const int top = static_cast<int>(hierarchy.levels.size()) - 1;
        if (config.loop_closures && top <= config.loop_max_level && top == config.num_levels)
            addLoopEdges(hierarchy.levels.back(), top, config, hierarchy.edges);

        return hierarchy;
    }

    void optimizeTopLevel(Hierarchy &hierarchy, const Config &config)
    {
        const auto start = std::chrono::steady_clock::now();
        const int level = static_cast<int>(hierarchy.levels.size()) - 1;
        std::vector<Node> &top = hierarchy.levels.back();
        const LevelParams params = levelParams(config, level);
        if (top.size() < 2)
            return;

        if (!config.top_pairwise)
        {
            std::vector<const Node *> window;
            for (const Node &n : top)
                window.push_back(&n);
            const WindowResult r = solveWindow(window, 0, params, config);
            for (std::size_t i = 0; i < top.size(); ++i)
                top[i].pose = r.poses[i];
            if (config.verbose)
                std::cout << "  top level (joint, " << top.size() << " nodes): voxels=" << r.voxels << ", error "
                          << r.initial_error << " -> " << r.final_error << ", " << seconds(start) << " s\n";
            return;
        }


        const std::vector<Node> before = top;
        double max_correction = 0.0;
        for (std::size_t i = 0; i + 1 < top.size(); ++i)
        {
            Node next = top[i + 1];
            next.pose = top[i].pose * before[i].pose.between(before[i + 1].pose);

            const WindowResult r = solveWindow({&top[i], &next}, 0, params, config);
            top[i + 1].pose = r.poses[1];
            max_correction = std::max(max_correction, gtsam::Pose3::Logmap(next.pose.between(r.poses[1])).norm());
        }
        if (config.verbose)
            std::cout << "  top level (pairwise, " << top.size() << " nodes): max pair correction=" << max_correction
                      << ", " << seconds(start) << " s\n";
    }

    void solvePoseGraph(Hierarchy &hierarchy, const Config &config)
    {
        const auto start = std::chrono::steady_clock::now();
        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initial;

        for (const auto &level : hierarchy.levels)
            for (const Node &node : level)
                initial.insert(nodeKey(node.id), node.pose);

        // Parent -> child and loop edges measured by the window BAs.
        const auto edge_noise = diagonal(config.edge_sigma_rot, config.edge_sigma_trans);
        for (const Edge &e : hierarchy.edges)
            graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(nodeKey(e.parent), nodeKey(e.child),
                                                                      e.T_parent_child, edge_noise);

                                                                      
        // Original odometry between consecutive scans 
        const auto odom_noise = diagonal(config.odom_sigma_rot, config.odom_sigma_trans);
        const std::vector<Node> &scans = hierarchy.levels.front();
        for (std::size_t i = 1; i < scans.size(); ++i)
            graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
                nodeKey(scans[i - 1].id), nodeKey(scans[i].id), scans[i - 1].pose.between(scans[i].pose), odom_noise);

        
        const auto top_noise = diagonal(config.top_sigma_rot, config.top_sigma_trans);
        for (const Node &node : hierarchy.levels.back())
            graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(nodeKey(node.id), node.pose, top_noise);
        graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(nodeKey(scans.front().id), scans.front().pose,
                                                                anchorNoise());

        gtsam::LevenbergMarquardtParams params;
        params.setMaxIterations(config.pgo_iterations);
        params.setRelativeErrorTol(1e-5);
        params.setAbsoluteErrorTol(1e-6);
        gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, params);
        const double initial_error = optimizer.error();
        const gtsam::Values result = optimizer.optimize();

        for (auto &level : hierarchy.levels)
            for (Node &node : level)
                node.pose = result.at<gtsam::Pose3>(nodeKey(node.id));

        if (config.verbose)
            std::cout << "  pose graph: nodes=" << initial.size() << ", factors=" << graph.size() << ", error "
                      << initial_error << " -> " << optimizer.error() << ", " << seconds(start) << " s\n";
    }

    Hierarchy runHierarchicalPass(std::vector<Node> &scans, const Config &config)
    {
        Hierarchy hierarchy = buildHierarchy(scans, config);
        if (config.verbose)
        {
            std::cout << "  hierarchy:";
            for (const auto &level : hierarchy.levels)
                std::cout << " " << level.size();
            std::cout << " nodes, " << hierarchy.edges.size() << " edges\n";
        }
        optimizeTopLevel(hierarchy, config);
        solvePoseGraph(hierarchy, config);
        scans = hierarchy.levels.front();
        return hierarchy;
    }

    WindowResult runFullPass(std::vector<Node> &scans, const Config &config, VoxelDebug *debug)
    {
        const auto start = std::chrono::steady_clock::now();
        std::vector<const Node *> all;
        for (const Node &n : scans)
            all.push_back(&n);
        WindowResult r = solveWindow(all, 0, levelParams(config, 0), config, debug);
        for (std::size_t i = 0; i < scans.size(); ++i)
            scans[i].pose = r.poses[i];
        if (config.verbose)
            std::cout << "  full BA: scans=" << scans.size() << ", voxels=" << r.voxels << ", points=" << r.points
                      << ", error " << r.initial_error << " -> " << r.final_error << " (" << r.iterations
                      << " it), " << seconds(start) << " s\n";
        return r;
    }

}
