#include "IMU_estimator.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <algorithm>

using cpp_robotics::IMU_Estimator;

int main() {
    gyro_model gyro(0.005, 1e-4);
    acc_model accelerator(0.01);
    IMU_Estimator imu_estimator(&gyro, &accelerator);

    std::ifstream file("imu_data.csv");
    std::string line;
    std::getline(file, line);   // 跳過標題

    double qw, qx, qy, qz;
    while (std::getline(file, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::stringstream ss(line);

        Measurement m;
        m.gyro = MatrixXd(3, 1);
        m.acc = MatrixXd(3, 1);
        ss >> m.timestamp
           >> m.gyro(0, 0) >> m.gyro(1, 0) >> m.gyro(2, 0)
           >> m.acc(0, 0) >> m.acc(1, 0) >> m.acc(2, 0)
           >> qw >> qx >> qy >> qz;   // 真值

        imu_estimator.process(m);
    }

    std::cout << "true q: " << qw << " " << qx << " " << qy << " " << qz << "\n";
    std::cout << "est  q: " << imu_estimator.state().block(0, 0, 4, 1).transpose() << "\n";
    std::cout << "bias  : " << imu_estimator.state().block(4, 0, 3, 1).transpose()
              << "   (true: 0.02 -0.015 0.01)\n";
    return 0;
}