/*
 * BA-LINS: one point-to-plane residual against a plane fixed at association.
 * An association with N same-plane points becomes N independent factors that
 * share (n,d). This matches minimizing thickness Σ ε² while allowing per-point
 * Huber / χ² (paper two-step outlier culling).
 */

#ifndef LIDAR_BA_FACTOR_H
#define LIDAR_BA_FACTOR_H

#include "common/types.h"

#include <ceres/ceres.h>

class LidarBaFactor : public ceres::SizedCostFunction<1, 7, 7, 1> {
public:
    LidarBaFactor(const Vector3d &point_lidar, const Vector3d &vel, const Vector3d &omega, double td_ref,
                  const Vector3d &unit_normal, double norm_inverse, double sigma_eps);

    bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override;

private:
    Vector3d point_lidar_;
    Vector3d vel_;
    Vector3d omega_;
    double td_ref_{0.0};
    Vector3d unit_normal_;
    double norm_inverse_{0.0};
    double sqrt_info_{1.0};
};

#endif
