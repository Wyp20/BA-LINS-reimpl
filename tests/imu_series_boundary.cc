#include "common/misc.h"

#include <cmath>
#include <iostream>

// Constant unit angular velocity and acceleration at 200 Hz.
int main() {
    std::deque<std::pair<IMU, IntegrationState>> window;
    for (int i = 0; i < 100; ++i) {
        IMU imu{};
        imu.time = 0.005 * i;
        imu.dt = 0.005;
        imu.dtheta.setConstant(imu.dt);
        imu.dvel.setConstant(imu.dt);
        window.emplace_back(imu, IntegrationState{});
    }

    for (double start : {0.050, 0.052}) {
        for (double end : {0.250, 0.252}) {
            std::vector<IMU> series;
            if (!MISC::getImuSeriesFromTo(window, start, end, series) || series.empty()) {
                return 1;
            }
            double angle = 0.0;
            double velocity = 0.0;
            for (size_t k = 1; k < series.size(); ++k) {
                angle += series[k].dtheta.x();
                velocity += series[k].dvel.x();
            }
            if (std::abs(angle - (end - start)) > 1e-9 ||
                std::abs(velocity - (end - start)) > 1e-9) {
                std::cerr << "Incorrect IMU integral over " << start << " to " << end << std::endl;
                return 1;
            }
        }
    }
    return 0;
}
