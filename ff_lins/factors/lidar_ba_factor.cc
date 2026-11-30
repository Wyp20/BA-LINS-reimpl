/*
 * BA-LINS: Frame-to-Frame Bundle Adjustment for LiDAR-Inertial Navigation
 * Built on FF-LINS (i2Nav Group, Wuhan University).
 */

#include "factors/lidar_ba_factor.h"

#include "common/rotation.h"

#include <Eigen/Dense>

LidarBaFactor::LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<Vector3d> &vel,
                             const std::vector<Vector3d> &omega, const std::vector<double> &td_ref, double std)
    : points_lidar_(points_lidar)
    , vel_(vel)
    , omega_(omega)
    , td_ref_(td_ref)
    , sqrt_info_(1.0 / std)
    , num_poses_(points_lidar.size()) {
    set_num_residuals(1);
    mutable_parameter_block_sizes()->clear();
    for (size_t i = 0; i < num_poses_; ++i) {
        mutable_parameter_block_sizes()->push_back(7); // pose: p(3) + q(x,y,z,w)
    }
    mutable_parameter_block_sizes()->push_back(7); // extrinsics p_b_l + q_b_l
    mutable_parameter_block_sizes()->push_back(1); // td
}

bool LidarBaFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const {
    const double *extrinsic = parameters[num_poses_];
    const double td         = parameters[num_poses_ + 1][0];

    Vector3d t_b_l(extrinsic[0], extrinsic[1], extrinsic[2]);
    Quaterniond q_b_l(extrinsic[6], extrinsic[3], extrinsic[4], extrinsic[5]);
    Matrix3d R_b_l = q_b_l.toRotationMatrix();

    // Project same-plane points into the world frame (eq. 8)
    std::vector<Vector3d> points_w(num_poses_);
    std::vector<Matrix3d> R_w_bb(num_poses_);
    std::vector<Vector3d> t_w_bb(num_poses_);
    std::vector<Vector3d> p_b(num_poses_);

    for (size_t i = 0; i < num_poses_; ++i) {
        const double *pose = parameters[i];
        Vector3d t_w_b(pose[0], pose[1], pose[2]);
        Quaterniond q_w_b(pose[6], pose[3], pose[4], pose[5]);
        Matrix3d R_w_b = q_w_b.toRotationMatrix();

        double dt             = td - td_ref_[i];
        Matrix3d R_b_bb       = Matrix3d::Identity() + Rotation::skewSymmetric(omega_[i] * dt);
        R_w_bb[i]             = R_w_b * R_b_bb;
        t_w_bb[i]             = t_w_b + vel_[i] * dt;
        p_b[i]                = R_b_l * points_lidar_[i] + t_b_l;
        points_w[i]           = R_w_bb[i] * p_b[i] + t_w_bb[i];
    }

    // Fit plane n^T p + d = 0 in world frame (least squares)
    Eigen::MatrixXd A(static_cast<int>(num_poses_), 3);
    Eigen::VectorXd b(static_cast<int>(num_poses_));
    for (size_t i = 0; i < num_poses_; ++i) {
        A.row(static_cast<int>(i)) = points_w[i].transpose();
        b(static_cast<int>(i))     = -1.0;
    }
    Vector3d n_raw = A.colPivHouseholderQr().solve(b);
    double inv_n   = 1.0 / n_raw.norm();
    Vector3d n_w   = n_raw * inv_n;
    double d_w     = inv_n;

    // Keep normal orientation consistent (avoid discontinuous flips).
    Vector3d centroid = Vector3d::Zero();
    for (const auto &pw : points_w) {
        centroid += pw;
    }
    centroid /= static_cast<double>(num_poses_);
    if (n_w.dot(centroid) + d_w < 0.0) {
        n_w = -n_w;
        d_w = -d_w;
    }

    // Residual = plane thickness Γ (eq. 9)
    double gamma = 0.0;
    std::vector<double> eps(num_poses_);
    for (size_t i = 0; i < num_poses_; ++i) {
        eps[i] = n_w.dot(points_w[i]) + d_w;
        gamma += eps[i] * eps[i];
    }
    gamma /= static_cast<double>(num_poses_);
    residuals[0] = sqrt_info_ * gamma;

    if (!jacobians) {
        return true;
    }

    const double inv_n_poses = 1.0 / static_cast<double>(num_poses_);

    // Paper omits ∂(n,d)/∂state; Jp_wi = (2/N) * ε_i * n^T  (eq. 12)
    for (size_t i = 0; i < num_poses_; ++i) {
        if (!jacobians[i]) {
            continue;
        }
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[i]);
        jaco.setZero();

        Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n_poses * eps[i]) * n_w.transpose();
        Jp *= sqrt_info_;

        // ∂r/∂δp
        jaco.block<1, 3>(0, 0) = Jp;
        // ∂r/∂δφ = -Jp * R_w_bb * [p_b]_×   (eq. 11)
        jaco.block<1, 3>(0, 3) = -Jp * R_w_bb[i] * Rotation::skewSymmetric(p_b[i]);
    }

    // Extrinsic Jacobians (eq. 13): sum over i of Jp_i * R_w_bbi  for δp_br
    // and -Jp_i * R_w_bbi * R_b_l * [p_r]_× for δφ_rb
    if (jacobians[num_poses_]) {
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[num_poses_]);
        jaco.setZero();
        Eigen::Matrix<double, 1, 3> j_p = Eigen::Matrix<double, 1, 3>::Zero();
        Eigen::Matrix<double, 1, 3> j_r = Eigen::Matrix<double, 1, 3>::Zero();
        for (size_t i = 0; i < num_poses_; ++i) {
            Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n_poses * eps[i]) * n_w.transpose();
            Jp *= sqrt_info_;
            j_p += Jp * R_w_bb[i];
            j_r += -Jp * R_w_bb[i] * R_b_l * Rotation::skewSymmetric(points_lidar_[i]);
        }
        jaco.block<1, 3>(0, 0) = j_p;
        jaco.block<1, 3>(0, 3) = j_r;
    }

    // Time-delay Jacobian (first-order, analogous to pairwise LidarFactor)
    if (jacobians[num_poses_ + 1]) {
        double j_td = 0.0;
        for (size_t i = 0; i < num_poses_; ++i) {
            Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n_poses * eps[i]) * n_w.transpose();
            Jp *= sqrt_info_;
            // ∂p_w/∂td ≈ R_w_b * [ω]_× * p_b + v
            const double *pose = parameters[i];
            Quaterniond q_w_b(pose[6], pose[3], pose[4], pose[5]);
            Matrix3d R_w_b = q_w_b.toRotationMatrix();
            Vector3d dp_dtd =
                R_w_b * Rotation::skewSymmetric(omega_[i]) * p_b[i] + vel_[i];
            j_td += (Jp * dp_dtd)(0);
        }
        jacobians[num_poses_ + 1][0] = j_td;
    }

    return true;
}
