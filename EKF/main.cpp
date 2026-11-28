#include <random>
#include "EKF.h"

int main() {
    Differential_drive g; GPS_Model h;
    cpp_robotics::EKF ekf(&g, &h);
    std::mt19937 gen(0); std::normal_distribution<double> n(0.0, 1.0);
    MatrixXd u(2, 1); u << 1.0, 0.1;
    MatrixXd xTrue = MatrixXd::Zero(4, 1), z(2, 1);
    for (int i = 0; i < 500; i++) {
        xTrue = g.g(xTrue, u, 0.1);                                     // true state
        ekf.predict(u);
        z << xTrue(0, 0) + 0.5 * n(gen), xTrue(1, 0) + 0.5 * n(gen);  // noisy GPS
        ekf.update(z);
    }
    std::cout << ekf.get_state().transpose() << std::endl;
    std::cout << xTrue.transpose() << std::endl;
}