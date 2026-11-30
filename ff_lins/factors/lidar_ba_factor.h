/*
 * BA-LINS multi-state plane-thickness factor (paper eqs. 9–13).
 * Residual options (route diagnosis H1):
 *   - Gamma:     r = Γ / σ_Γ
 *   - SqrtGamma: r = √Γ / √σ_Γ  (same cost scale Γ/σ_Γ, better conditioning)
 * Plane (n,d) is re-fit by PCA each Evaluate (relative F2F BA — not frozen).
 */

#ifndef LIDAR_BA_FACTOR_H
#define LIDAR_BA_FACTOR_H

#include "common/types.h"

#include <ceres/ceres.h>

#include <vector>

enum class BaResidualMode {
    Gamma     = 0,
    SqrtGamma = 1,
};

class LidarBaFactor : public ceres::CostFunction {
public:
    LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<int> &pose_index,
                  const std::vector<Vector3d> &vel, const std::vector<Vector3d> &omega,
                  const std::vector<double> &td_ref, size_t num_poses, double sigma_gamma,
                  BaResidualMode mode = BaResidualMode::SqrtGamma);

    LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<Vector3d> &vel,
                  const std::vector<Vector3d> &omega, const std::vector<double> &td_ref, double sigma_gamma,
                  BaResidualMode mode = BaResidualMode::SqrtGamma);

    bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override;

private:
    void initParameterBlocks();
    void setWeight(double sigma_gamma);

    std::vector<Vector3d> points_lidar_;
    std::vector<int> pose_index_;
    std::vector<Vector3d> vel_;
    std::vector<Vector3d> omega_;
    std::vector<double> td_ref_;
    BaResidualMode mode_{BaResidualMode::SqrtGamma};
    double sqrt_info_{1.0}; // multiplies Γ or √Γ depending on mode
    size_t num_poses_{0};
    size_t num_points_{0};
};

#endif
