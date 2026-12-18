#include "factors/lidar_ba_factor.h"
#include "factors/pose_manifold.h"
#include <array>
#include <iostream>
#include <random>

int main() {
    std::mt19937 generator(42);
    std::normal_distribution<double> normal;
    auto sample = [&]() { return Vector3d(normal(generator), normal(generator), normal(generator)); };
    PoseManifold manifold;
    double worst = 0;
    int count = 0;
    for (int trial = 0; trial < 100; ++trial) {
        const int n = 5 + trial % 6;
        using Block = std::array<double, 7>;
        std::vector<Block> state(n + 2), jac(n + 2);
        std::vector<double *> params, derivatives;
        std::vector<Vector3d> points, velocity, omega;
        std::vector<double> times;
        std::vector<int> indices;
        for (int i = 0; i < n + 2; ++i) {
            Eigen::Map<Vector3d> translation(state[i].data());
            Eigen::Map<Eigen::Quaterniond> rotation(state[i].data() + 3);
            translation = sample() * 0.05;
            rotation = Eigen::AngleAxisd(0.03, sample().normalized());
            params.push_back(state[i].data());
            derivatives.push_back(jac[i].data());
        }
        state.back()[0] = 0.002;
        for (int i = 0; i < n; ++i) {
            auto point = sample();
            point.z() = 2 + 0.02 * point.z();
            points.push_back(point);
            velocity.push_back(sample());
            omega.push_back(sample());
            times.push_back(normal(generator) * 0.001);
            indices.push_back(i);
        }
        LidarBaFactor factor(points, indices, velocity, omega, times, n, 0.001);
        double residual;
        if (!factor.Evaluate(params.data(), &residual, derivatives.data())) return 1;
        for (int i = 0; i < n + 2; ++i) {
            const bool delay = i == n + 1;
            for (int j = 0; j < (delay ? 1 : 6); ++j) {
                const Block initial = state[i];
                auto evaluate = [&](double step) {
                    double delta[6] = {};
                    delta[j] = step;
                    if (delay) state[i][0] = initial[0] + step;
                    else manifold.Plus(initial.data(), delta, state[i].data());
                    double value;
                    if (!factor.Evaluate(params.data(), &value, nullptr)) std::abort();
                    state[i] = initial;
                    return value;
                };
                const double h = 1e-6;
                const double numerical = (evaluate(h) - evaluate(-h)) / (2 * h);
                const double error = std::abs(numerical - jac[i][j]);
                if (!std::isfinite(error) || error > 1e-5) {
                    std::cerr << trial << " " << i << " " << j << " " << numerical << " " << jac[i][j] << "\n";
                    return 1;
                }
                worst = std::max(worst, error);
                ++count;
            }
        }
    }
    std::cout << count << " derivatives, max absolute error " << worst << "\n";
}
