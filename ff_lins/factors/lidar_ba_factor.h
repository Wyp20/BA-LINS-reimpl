/*
 * BA-LINS: Frame-to-Frame Bundle Adjustment for LiDAR-Inertial Navigation
 * Built on FF-LINS (i2Nav Group, Wuhan University).
 *
 * Plane-thickness BA residual (paper eqs. 9–13): one scalar residual over
 * N keyframe poses + LiDAR-IMU extrinsics (+ optional time delay).
 */

#ifndef LIDAR_BA_FACTOR_H
#define LIDAR_BA_FACTOR_H

#include "common/types.h"

#include <ceres/ceres.h>

#include <vector>

class LidarBaFactor : public ceres::CostFunction {
public:
    // points_lidar: same-plane points in each keyframe's LiDAR frame
    // vel/omega/td: per-keyframe INS kinematics used for time-delay compensation
    LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<Vector3d> &vel,
                  const std::vector<Vector3d> &omega, const std::vector<double> &td_ref, double std);

    bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override;

private:
    std::vector<Vector3d> points_lidar_;
    std::vector<Vector3d> vel_;
    std::vector<Vector3d> omega_;
    std::vector<double> td_ref_;
    double sqrt_info_{1.0};
    size_t num_poses_{0};
};

#endif // LIDAR_BA_FACTOR_H
