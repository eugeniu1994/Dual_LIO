#include "hba/voxel_plane_factor.hpp"

#include <Eigen/Eigenvalues>
#include <gtsam/geometry/SO3.h>

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace hba
{
    void VoxelPlaneFactor::addGroup(gtsam::Key key, const PointGroup &group)
    {
        if (group.count <= 0)
            return;

        for (gtsam::Key k : keys_)
            if (k == key)
                throw std::invalid_argument("VoxelPlaneFactor::addGroup: key added twice");

        keys_.push_back(key);
        groups_.push_back({group.count, group.mean(), group.covariance()});
        total_points_ += group.count;
    }

    //get the plane statistics, center, normal, min lambda
    VoxelPlaneFactor::Evaluation VoxelPlaneFactor::evaluate(const gtsam::Values &values) const
    {
        const std::size_t K = groups_.size();
        Evaluation ev;
        ev.R.resize(K);
        ev.mu.resize(K);

        const double inv_N = 1.0 / static_cast<double>(total_points_);
        V3D mean = V3D::Zero();
        for (std::size_t k = 0; k < K; ++k)
        {
            const gtsam::Pose3 &T = values.at<gtsam::Pose3>(keys_[k]); //CURRENT ESTIMATEs poses 
            ev.R[k] = T.rotation().matrix();
            ev.mu[k] = ev.R[k] * groups_[k].mean + T.translation();
            mean += groups_[k].n * inv_N * ev.mu[k];
        }

        M3D scatter = M3D::Zero();
        for (std::size_t k = 0; k < K; ++k)
        {
            const V3D d = ev.mu[k] - mean;
            scatter += groups_[k].n * inv_N * (ev.R[k] * groups_[k].cov * ev.R[k].transpose() + d * d.transpose());
        }

        const Eigen::SelfAdjointEigenSolver<M3D> eig(scatter);
        ev.plane.centroid = mean;
        ev.plane.normal = eig.eigenvectors().col(0);
        ev.plane.lambda_min = std::max(0.0, eig.eigenvalues()(0)); //I have to check if this is sorted ascend,
        return ev;
    }

    // cov of resid,  fixed (Eigen) and  plane thickness + sensor noise (our)
    double VoxelPlaneFactor::variance(const Evaluation &ev) const
    {
        return params_.model == Model::PointToPlane ? ev.plane.lambda_min + params_.point_var
                                                    : params_.sigma * params_.sigma;
    }

    double VoxelPlaneFactor::robustWeight(double u) const
    {
        const double a = std::abs(u);
        return (params_.huber_k <= 0.0 || a <= params_.huber_k) ? 1.0 : params_.huber_k / a;
    }

    double VoxelPlaneFactor::robustLoss(double u) const
    {
        const double a = std::abs(u);
        const double k = params_.huber_k;
        return (k <= 0.0 || a <= k) ? 0.5 * u * u : k * a - 0.5 * k * k;
    }

    double VoxelPlaneFactor::error(const gtsam::Values &values) const
    {
        const Evaluation ev = evaluate(values); // center, normal and lmabda
        const V3D &n = ev.plane.normal;
        const double var = variance(ev);
        const double inv_sigma = 1.0 / std::sqrt(var);

        double e = 0.0;
        for (std::size_t k = 0; k < groups_.size(); ++k) //for each voxel
        {
            const Group &g = groups_[k];
            const V3D a = ev.R[k].transpose() * n; // normal in the scan frame
            const double d = n.dot(ev.mu[k] - ev.plane.centroid); //p2plane cost

            e += g.n * robustLoss(d * inv_sigma);       // mean term
            e += 0.5 * g.n * a.dot(g.cov * a) / var;    
        }
        return e;
    }

    std::shared_ptr<gtsam::GaussianFactor> VoxelPlaneFactor::linearize(const gtsam::Values &values) const
    {
        const Evaluation ev = evaluate(values); //center, normal and lmabda
        const V3D &n = ev.plane.normal;
        const std::size_t K = groups_.size();
        const double var = variance(ev);
        const double inv_s2 = 1.0 / var;
        const double inv_sigma = 1.0 / std::sqrt(var);
        const double inv_N = 1.0 / static_cast<double>(total_points_);

        const bool coupled = !(params_.model == Model::PointToPlane && params_.fixed_plane);

        std::vector<Eigen::Matrix<double, 1, 6>> g(K);
        std::vector<V3D> a(K);
        std::vector<double> d(K), c(K), w(K);
        double S = 0.0, sum_cd = 0.0;

        for (std::size_t k = 0; k < K; ++k)
        {
            const Group &grp = groups_[k];
            a[k] = ev.R[k].transpose() * n;

            g[k].head<3>() = grp.mean.cross(a[k]).transpose(); 
            g[k].tail<3>() = a[k].transpose();                  

            d[k] = n.dot(ev.mu[k] - ev.plane.centroid); //residual

            c[k] = grp.n * robustWeight(d[k] * inv_sigma); // robust count
            w[k] = coupled ? grp.n * inv_N : 0.0;          // weight of group k in the voxel mean (0: plane fixed)
            
            S += c[k];
            sum_cd += c[k] * d[k];
        }

        std::vector<gtsam::Matrix> Hs;
        std::vector<gtsam::Vector> bs;
        Hs.reserve(K * (K + 1) / 2);
        bs.reserve(K);
        double f = 0.0;

        for (std::size_t i = 0; i < K; ++i)
        {
            for (std::size_t j = i; j < K; ++j)
            {
                const double M = (i == j ? c[i] : 0.0) - c[i] * w[j] - c[j] * w[i] + w[i] * w[j] * S;
                gtsam::Matrix6 H = (inv_s2 * M) * g[i].transpose() * g[j];
                if (i == j)
                {
                    const M3D A = gtsam::SO3::Hat(a[i]);
                    H.topLeftCorner<3, 3>() += inv_s2 * groups_[i].n * A * groups_[i].cov * A.transpose();
                }
                Hs.emplace_back(H);
            }

            gtsam::Vector6 b = -inv_s2 * (c[i] * d[i] - w[i] * sum_cd) * g[i].transpose();
            const M3D A = gtsam::SO3::Hat(a[i]);
            b.head<3>() += inv_s2 * groups_[i].n * A * groups_[i].cov * a[i];
            bs.emplace_back(b);

            f += inv_s2 * (c[i] * d[i] * d[i] + groups_[i].n * a[i].dot(groups_[i].cov * a[i]));
        }

        return std::make_shared<gtsam::HessianFactor>(keys_, Hs, bs, f);
    }

    std::vector<V3D> VoxelPlaneFactor::groupMeansWorld(const gtsam::Values &values) const
    {
        return evaluate(values).mu;
    }

    VoxelPlaneFactor::Plane VoxelPlaneFactor::plane(const gtsam::Values &values) const
    {
        return evaluate(values).plane;
    }

    void VoxelPlaneFactor::print(const std::string &s, const gtsam::KeyFormatter &formatter) const
    {
        std::cout << s << "VoxelPlaneFactor(points=" << total_points_ << ", keys=";
        for (gtsam::Key k : keys_)
            std::cout << formatter(k) << " ";
        std::cout << ")\n";
    }

} // namespace hba
