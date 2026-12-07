#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <Eigen/Core>
#include <memory>
#include <vector>

#include "utils.h"

namespace hba
{
    // mean and cov of a voxel of points
    struct PointGroup
    {
        int count = 0;
        V3D sum = V3D::Zero();
        M3D sum_outer = M3D::Zero();

        void add(const V3D &p)
        {
            ++count;
            sum += p;
            sum_outer.noalias() += p * p.transpose();
        }
        V3D mean() const { return sum / count; }
        M3D covariance() const
        {
            const V3D m = mean();
            return sum_outer / count - m * m.transpose();
        }
    };

    //custom gtsam factor 
    class VoxelPlaneFactor : public gtsam::NonlinearFactor
    {
    public:
        using shared_ptr = std::shared_ptr<VoxelPlaneFactor>;

        // fixed_plane = true (PointToPlane only): plane held fixed like in the filter (block-diagonal Hessian).
        enum class Model
        {
            Eigen,   // the idea of the balm , with fixed cov var = sigma^2 
            PointToPlane //the one used in the filtering, var = lambda_min + point_var 
        };

        struct Params
        {
            Model model = Model::Eigen;
            double sigma = 0.03;      // Eigen: point-to-plane noise,  used only for balm test,
            double point_var = 0.001; // this is taken from LASER_POINT_COV
            double huber_k = 1.0;
            bool fixed_plane = false; // PointToPlane: linearize with the plane held fixed (filter style)
        };

        struct Plane
        {
            V3D centroid = V3D::Zero();
            V3D normal = V3D::UnitZ();
            double lambda_min = 0.0;
        };

        explicit VoxelPlaneFactor(const Params &params) : params_(params) {}

        // Add the points one pose (key) sees in this voxel.
        void addGroup(gtsam::Key key, const PointGroup &group);

        int numPoints() const { return total_points_; }
        std::size_t numGroups() const { return groups_.size(); }

        std::vector<V3D> groupMeansWorld(const gtsam::Values &values) const;
        Plane plane(const gtsam::Values &values) const;


        std::size_t dim() const override { return 6; }
        double error(const gtsam::Values &values) const override;
        std::shared_ptr<gtsam::GaussianFactor> linearize(const gtsam::Values &values) const override;
        void print(const std::string &s = "", const gtsam::KeyFormatter &formatter = gtsam::DefaultKeyFormatter) const override;

    private:
        struct Group
        {
            int n = 0;
            V3D mean;    
            M3D cov;      
        };

        struct Evaluation
        {
            std::vector<M3D> R;  
            std::vector<V3D> mu; 
            Plane plane;
        };

        Evaluation evaluate(const gtsam::Values &values) const;
        double variance(const Evaluation &ev) const;
        double robustWeight(double normalized_residual) const;
        double robustLoss(double normalized_residual) const;

        Params params_;
        std::vector<Group> groups_; 
        int total_points_ = 0;
    };

} // namespace hba
