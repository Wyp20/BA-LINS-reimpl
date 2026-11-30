#include "factors/lidar_ba_factor.h"

#include "common/rotation.h"

#include <Eigen/Dense>
#include <cmath>

namespace {

bool fitPlanePca(const std::vector<Vector3d> &points, Vector3d &n_w, double &d_w) {
    const size_t n = points.size();
    if (n < 3) {
        return false;
    }
    Vector3d centroid = Vector3d::Zero();
    for (const auto &p : points) {
        centroid += p;
    }
    centroid /= static_cast<double>(n);

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto &p : points) {
        Vector3d d = p - centroid;
        cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    if (solver.info() != Eigen::Success) {
        return false;
    }
    n_w = solver.eigenvectors().col(0);
    d_w = -n_w.dot(centroid);
    if (n_w.dot(centroid) + d_w < 0.0) {
        n_w = -n_w;
        d_w = -d_w;
    }
    return true;
}

} // namespace

void LidarBaFactor::initParameterBlocks() {
    set_num_residuals(1);
    mutable_parameter_block_sizes()->clear();
    for (size_t i = 0; i < num_poses_; ++i) {
        mutable_parameter_block_sizes()->push_back(7);
    }
    mutable_parameter_block_sizes()->push_back(7);
    mutable_parameter_block_sizes()->push_back(1);
}

void LidarBaFactor::setWeight(double sigma_gamma) {
    // Soft floors: keep adaptivity but avoid insane weights when local Γ≈0.
    if (mode_ == BaResidualMode::SqrtGamma) {
        const double sg = std::max(sigma_gamma, 1e-6);
        sqrt_info_      = 1.0 / std::sqrt(sg);
        if (sqrt_info_ > 1e3) {
            sqrt_info_ = 1e3; // σ_√Γ >= 1e-3
        }
    } else {
        const double sg = std::max(sigma_gamma, 1e-6);
        sqrt_info_      = 1.0 / sg;
        if (sqrt_info_ > 1e4) {
            sqrt_info_ = 1e4; // σ_Γ >= 1e-4 (paper-era cap)
        }
    }
}

LidarBaFactor::LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<int> &pose_index,
                             const std::vector<Vector3d> &vel, const std::vector<Vector3d> &omega,
                             const std::vector<double> &td_ref, size_t num_poses, double sigma_gamma,
                             BaResidualMode mode)
    : points_lidar_(points_lidar)
    , pose_index_(pose_index)
    , vel_(vel)
    , omega_(omega)
    , td_ref_(td_ref)
    , mode_(mode)
    , num_poses_(num_poses)
    , num_points_(points_lidar.size()) {
    setWeight(sigma_gamma);
    initParameterBlocks();
}

LidarBaFactor::LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<Vector3d> &vel,
                             const std::vector<Vector3d> &omega, const std::vector<double> &td_ref,
                             double sigma_gamma, BaResidualMode mode)
    : points_lidar_(points_lidar)
    , vel_(vel)
    , omega_(omega)
    , td_ref_(td_ref)
    , mode_(mode)
    , num_poses_(points_lidar.size())
    , num_points_(points_lidar.size()) {
    pose_index_.resize(num_points_);
    for (size_t i = 0; i < num_points_; ++i) {
        pose_index_[i] = static_cast<int>(i);
    }
    setWeight(sigma_gamma);
    initParameterBlocks();
}

bool LidarBaFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const {
    const double *extrinsic = parameters[num_poses_];
    const double td         = parameters[num_poses_ + 1][0];

    Vector3d t_b_l(extrinsic[0], extrinsic[1], extrinsic[2]);
    Quaterniond q_b_l(extrinsic[6], extrinsic[3], extrinsic[4], extrinsic[5]);
    Matrix3d R_b_l = q_b_l.toRotationMatrix();

    std::vector<Matrix3d> R_w_b_list(num_poses_);
    std::vector<Matrix3d> R_b_bb_list(num_poses_);
    std::vector<Matrix3d> R_w_bb(num_poses_);
    std::vector<Vector3d> t_w_bb(num_poses_);
    std::vector<Vector3d> points_w(num_points_);
    std::vector<Vector3d> p_b(num_points_);

    // Per-point td / ω (one point per pose in default 2nd-NN mode).
    for (size_t i = 0; i < num_points_; ++i) {
        const size_t pi  = static_cast<size_t>(pose_index_[i]);
        const double *pose = parameters[pi];
        Vector3d t_w_b(pose[0], pose[1], pose[2]);
        Quaterniond q_w_b(pose[6], pose[3], pose[4], pose[5]);
        Matrix3d R_w_b = q_w_b.toRotationMatrix();
        R_w_b_list[pi] = R_w_b;

        const double dt = td - td_ref_[i];
        Matrix3d R_b_bb = Matrix3d::Identity() + Rotation::skewSymmetric(omega_[i] * dt);
        R_b_bb_list[pi] = R_b_bb;
        R_w_bb[pi]      = R_w_b * R_b_bb;
        t_w_bb[pi]      = t_w_b + vel_[i] * dt;

        p_b[i]      = R_b_l * points_lidar_[i] + t_b_l;
        points_w[i] = R_w_bb[pi] * p_b[i] + t_w_bb[pi];
    }

    Vector3d n_w;
    double d_w = 0.0;
    if (!fitPlanePca(points_w, n_w, d_w)) {
        residuals[0] = 0.0;
        if (jacobians) {
            for (size_t i = 0; i < num_poses_ + 2; ++i) {
                if (jacobians[i]) {
                    Eigen::Map<Eigen::Matrix<double, 1, Eigen::Dynamic, Eigen::RowMajor>> j(
                        jacobians[i], 1, parameter_block_sizes()[static_cast<int>(i)]);
                    j.setZero();
                }
            }
        }
        return true;
    }

    double gamma = 0.0;
    std::vector<double> eps(num_points_);
    for (size_t i = 0; i < num_points_; ++i) {
        eps[i] = n_w.dot(points_w[i]) + d_w;
        gamma += eps[i] * eps[i];
    }
    gamma /= static_cast<double>(num_points_);

    const double sqrt_gamma = std::sqrt(std::max(gamma, 0.0));
    if (mode_ == BaResidualMode::SqrtGamma) {
        residuals[0] = sqrt_info_ * sqrt_gamma;
    } else {
        residuals[0] = sqrt_info_ * gamma;
    }

    if (!jacobians) {
        return true;
    }

    // ∂Γ/∂p_i = (2/N) ε_i nᵀ ; for √Γ multiply by 1/(2√Γ).
    // Clamp √Γ in the denominator — otherwise J → ∞ as Γ→0 and Ceres blows up (seen as
    // km-scale Z drift on 120s with uncapped 1/(2√Γ)).
    const double inv_n = 1.0 / static_cast<double>(num_points_);
    double dres_dgamma = sqrt_info_;
    if (mode_ == BaResidualMode::SqrtGamma) {
        dres_dgamma = sqrt_info_ * 0.5 / std::max(sqrt_gamma, 1e-4);
    }

    for (size_t pi = 0; pi < num_poses_; ++pi) {
        if (jacobians[pi]) {
            Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[pi]);
            jaco.setZero();
        }
    }

    for (size_t i = 0; i < num_points_; ++i) {
        const size_t pi = static_cast<size_t>(pose_index_[i]);
        if (!jacobians[pi]) {
            continue;
        }
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[pi]);
        Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n * eps[i] * dres_dgamma) * n_w.transpose();
        Vector3d p_bb                 = R_b_bb_list[pi] * p_b[i];
        jaco.block<1, 3>(0, 0) += Jp;
        jaco.block<1, 3>(0, 3) += -Jp * R_w_b_list[pi] * Rotation::skewSymmetric(p_bb);
    }

    if (jacobians[num_poses_]) {
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[num_poses_]);
        jaco.setZero();
        Eigen::Matrix<double, 1, 3> j_p = Eigen::Matrix<double, 1, 3>::Zero();
        Eigen::Matrix<double, 1, 3> j_r = Eigen::Matrix<double, 1, 3>::Zero();
        for (size_t i = 0; i < num_points_; ++i) {
            const size_t pi                = static_cast<size_t>(pose_index_[i]);
            Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n * eps[i] * dres_dgamma) * n_w.transpose();
            j_p += Jp * R_w_bb[pi];
            j_r += -Jp * R_w_bb[pi] * R_b_l * Rotation::skewSymmetric(points_lidar_[i]);
        }
        jaco.block<1, 3>(0, 0) = j_p;
        jaco.block<1, 3>(0, 3) = j_r;
    }

    if (jacobians[num_poses_ + 1]) {
        double j_td = 0.0;
        for (size_t i = 0; i < num_points_; ++i) {
            const size_t pi                = static_cast<size_t>(pose_index_[i]);
            Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n * eps[i] * dres_dgamma) * n_w.transpose();
            Vector3d dp_dtd = R_w_b_list[pi] * Rotation::skewSymmetric(omega_[i]) * p_b[i] + vel_[i];
            j_td += (Jp * dp_dtd)(0);
        }
        jacobians[num_poses_ + 1][0] = j_td;
    }

    return true;
}
