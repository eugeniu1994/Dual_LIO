#include "utils.h"
#include <regex>
#include <pcl/registration/gicp.h>

M3D Eye3d(M3D::Identity());
V3D Zero3d(0, 0, 0);

bool use_trees = false;

double planarity_threshold = 0.04;
bool world_orientation = true;

V3D calculateStdDev(const std::vector<V3D> &measurements, const V3D &mean)
{
    V3D sum = Zero3d;
    for (const auto &measurement : measurements)
    {
        V3D diff = measurement - mean;
        sum += diff.cwiseProduct(diff);
    }
    return (sum / measurements.size()).cwiseSqrt();
}

double calculateMean(const std::vector<double> &values)
{
    double sum = std::accumulate(values.begin(), values.end(), 0.0);
    return sum / values.size();
}

double calculateMedian(std::vector<double> values)
{
    std::sort(values.begin(), values.end()); // sort the vector

    if (values.size() % 2 == 0)
    {
        // even number of elements, average the two middle values
        return (values[values.size() / 2 - 1] + values[values.size() / 2]) / 2.0;
    }
    else
    {
        return values[values.size() / 2];
    }
}

V3D gnss::computeWeightedAverage(const std::vector<V3D> &measurements, const std::vector<V3D> &covariances)
{
    V3D weighted_sum(0.0, 0.0, 0.0);
    V3D weight_sum(0.0, 0.0, 0.0);

    for (size_t i = 0; i < measurements.size(); ++i)
    {
        V3D weight = covariances[i].cwiseInverse();
        weighted_sum += measurements[i].cwiseProduct(weight);
        weight_sum += weight;
    }

    return weighted_sum.cwiseQuotient(weight_sum);
}

void computeTransformation(const std::vector<V3D> &gnss_points,
                           const std::vector<V3D> &mls_points,
                           M3D &R, V3D &t)
{

    assert(gnss_points.size() == mls_points.size() && "computeTransformation -> Point sets must have the same size");

    int n = gnss_points.size();

    V3D centroid_gnss = Zero3d;
    V3D centroid_mls = Zero3d;

    for (int i = 0; i < n; ++i)
    {
        centroid_gnss += gnss_points[i];
        centroid_mls += mls_points[i];
    }

    centroid_gnss /= n;
    centroid_mls /= n;

    std::vector<V3D> centered_gnss(n), centered_mls(n);
    for (int i = 0; i < n; ++i)
    {
        centered_gnss[i] = gnss_points[i] - centroid_gnss;
        centered_mls[i] = mls_points[i] - centroid_mls;
    }

    // Compute covariance matrix
    M3D covariance = M3D::Zero();
    for (int i = 0; i < n; ++i)
    {
        covariance += centered_gnss[i] * centered_mls[i].transpose();
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    M3D U = svd.matrixU();
    M3D V = svd.matrixV();

    // Compute rotation
    R = V * U.transpose();

    // Handle the special case of reflection
    if (R.determinant() < 0)
    {
        V.col(2) *= -1;
        R = V * U.transpose();
    }

    // Compute translation
    t = centroid_mls - R * centroid_gnss;
}

std::vector<std::string> expandBagPattern(const std::string &pattern_path)
{
    namespace fs = boost::filesystem;
    std::vector<std::string> results;

    fs::path p(pattern_path);
    fs::path dir = p.parent_path();               
    std::string filename = p.filename().string(); 

    if (dir.empty())
        dir = ".";

    std::string regex_pattern = std::regex_replace(filename, std::regex("\\*"), ".*");
    std::regex re(regex_pattern);

    if (!fs::exists(dir) || !fs::is_directory(dir))
    {
        std::cerr << "Directory does not exist: " << dir << std::endl;
        return results;
    }

    for (auto &entry : fs::directory_iterator(dir))
    {
        if (fs::is_regular_file(entry.path()))
        {
            std::string fname = entry.path().filename().string();
            if (std::regex_match(fname, re))
            {
                results.push_back(entry.path().string());
            }
        }
    }

    std::sort(results.begin(), results.end());
    return results;
}

bool Hessian_Degeneracy(const std::string &str, Matrix6d &H, bool fix_hessian, double min_eigenvalue)
{
    Eigen::SelfAdjointEigenSolver<Matrix6d> es(H);

    if (es.info() != Eigen::Success)
    {
        std::cerr << "\n[WARN] Hessian eigen decomposition failed." << std::endl;

        if (fix_hessian)
        {
            H += min_eigenvalue * Matrix6d::Identity();
        }
        return true;
    }

    Vector6d evals = es.eigenvalues();
    Matrix6d V = es.eigenvectors();

    const double lambda_min = evals.minCoeff();
    const double lambda_max = evals.maxCoeff();

    bool degenerate = false;

    if (lambda_min <= min_eigenvalue)
    {
        degenerate = true;
    }

    std::cout<<"Matrix: "<<str<<std::endl;
    std::cerr << "       eigenvalues: " << evals.transpose() << "\n";
    std::cerr << "       lambda_min: " << lambda_min << "\n";
    std::cerr << "       lambda_max: " << lambda_max << std::endl;

    if (degenerate)
    {
        std::cerr << "\n[WARN] Degenerate Hessian detected.\n";
        std::cerr << "       eigenvalues: " << evals.transpose() << "\n";
        std::cerr << "       lambda_min: " << lambda_min << "\n";
        std::cerr << "       lambda_max: " << lambda_max << std::endl;

        if (fix_hessian)
        {
            Vector6d evals_fixed = evals;

            for (int k = 0; k < 6; ++k)
            {
                if (evals_fixed[k] < min_eigenvalue)
                {
                    evals_fixed[k] = min_eigenvalue;
                }
            }

            H = V * evals_fixed.asDiagonal() * V.transpose();

            std::cerr << "\n [WARN] Hessian regularized with min eigenvalue: " << min_eigenvalue << std::endl;
        }

        std::cout << "very bad data,  press enter to continue ..." << std::endl;
        std::cin.get();
    }

    return degenerate;
}

bool LoadGNSS2MLS(const std::string &file_path, Sophus::SE3 &T_gnss_to_mls)
{
    std::ifstream fin(file_path);
    if (!fin.is_open())
    {
        std::cerr << "Failed to open file: "
                  << file_path << std::endl;
        return false;
    }

    V3D t;
    M3D R;

    // Read translation
    fin >> t.x() >> t.y() >> t.z();

    // Read rotation matrix
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            fin >> R(r, c);
        }
    }

    fin.close();

    T_gnss_to_mls = Sophus::SE3(R, t);
    return true;
}


// double ranging_cov = 0.01;
// double angle_cov = 0.01;

// double max_voxel_size = 1.0;
// int max_layer = 2;

// double min_eigen_value = 0.003;

// int max_cov_points_size = 1000;
// int max_points_size = 1000;
