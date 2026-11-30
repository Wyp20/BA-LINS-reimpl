#include "factors/lidar_ba_factor.h"

#include "common/rotation.h"

#include <cmath>

LidarBaFactor::LidarBaFactor(const Vector3d &point_lidar, const Vector3d &vel, const Vector3d &omega, double td_ref,
                             const Vector3d &unit_normal, double norm_inverse, double sigma_eps)
    : point_lidar_(point_lidar)
    , vel_(vel)
    , omega_(omega)
    , td_ref_(td_ref)
    , unit_normal_(unit_normal)
    , norm_inverse_(norm_inverse) {
    sqrt_info_ = 1.0 / std::max(sigma_eps, 1e-3);
}

bool LidarBaFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const {
    // parameters: pose (7), extrinsic (7), td (1)
    Vector3d t_w_b(parameters[0][0], parameters[0][1], parameters[0][2]);
    Quaterniond q_w_b(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);
    Matrix3d R_w_b = q_w_b.toRotationMatrix();

    Vector3d t_b_l(parameters[1][0], parameters[1][1], parameters[1][2]);
    Quaterniond q_b_l(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);
    Matrix3d R_b_l = q_b_l.toRotationMatrix();
    const double td = parameters[2][0];

    const double dt = td - td_ref_;
    Matrix3d R_b_bb = Matrix3d::Identity() + Rotation::skewSymmetric(omega_ * dt);
    Matrix3d R_w_bb = R_w_b * R_b_bb;
    Vector3d t_w_bb = t_w_b + vel_ * dt;
    Vector3d p_b    = R_b_l * point_lidar_ + t_b_l;
    Vector3d p_w    = R_w_bb * p_b + t_w_bb;

    residuals[0] = sqrt_info_ * (unit_normal_.dot(p_w) + norm_inverse_);

    if (!jacobians) {
        return true;
    }

    Eigen::Matrix<double, 1, 3> Jp = sqrt_info_ * unit_normal_.transpose();
    Vector3d p_bb                 = R_b_bb * p_b;

    if (jacobians[0]) {
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[0]);
        jaco.setZero();
        jaco.block<1, 3>(0, 0) = Jp;
        jaco.block<1, 3>(0, 3) = -Jp * R_w_b * Rotation::skewSymmetric(p_bb);
    }
    if (jacobians[1]) {
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[1]);
        jaco.setZero();
        jaco.block<1, 3>(0, 0) = Jp * R_w_bb;
        jaco.block<1, 3>(0, 3) = -Jp * R_w_bb * R_b_l * Rotation::skewSymmetric(point_lidar_);
    }
    if (jacobians[2]) {
        Vector3d dp_dtd = R_w_b * Rotation::skewSymmetric(omega_) * p_b + vel_;
        jacobians[2][0] = (Jp * dp_dtd)(0);
    }
    return true;
}
