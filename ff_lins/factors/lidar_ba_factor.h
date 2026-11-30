/*
 * BA-LINS: Frame-to-Frame Bundle Adjustment for LiDAR-Inertial Navigation
 * Built on FF-LINS (i2Nav Group, Wuhan University).
 *
 * Plane-thickness BA residual (paper eqs. 9–13): one scalar residual over
 * unique keyframe poses + LiDAR-IMU extrinsics (+ optional time delay).
 * Multiple LiDAR points may share the same pose (e.g. all 5 neighbors).
 */

#ifndef LIDAR_BA_FACTOR_H
#define LIDAR_BA_FACTOR_H

#include "common/types.h"

#include <ceres/ceres.h>

#include <vector>

class LidarBaFactor : public ceres::CostFunction {
public:
    // points_lidar / vel / omega / td_ref: per-point (size M)
    // pose_index: for each point, index into the unique pose parameter list [0, P)
    LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<int> &pose_index,
                  const std::vector<Vector3d> &vel, const std::vector<Vector3d> &omega,
                  const std::vector<double> &td_ref, size_t num_poses, double std);

    // Back-compat: one point per pose (pose_index = 0..N-1)
    LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<Vector3d> &vel,
                  const std::vector<Vector3d> &omega, const std::vector<double> &td_ref, double std);

    bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override;

private:
    void initParameterBlocks();

    std::vector<Vector3d> points_lidar_;
    std::vector<int> pose_index_;
    std::vector<Vector3d> vel_;
    std::vector<Vector3d> omega_;
    std::vector<double> td_ref_;
    double sqrt_info_{1.0};
    size_t num_poses_{0};
    size_t num_points_{0};
};

#endif // LIDAR_BA_FACTOR_H
