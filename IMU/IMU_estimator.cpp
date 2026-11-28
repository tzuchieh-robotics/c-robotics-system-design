#include <iostream>
#include "IMU_estimator.h"

#include "Eigen/Dense"


using Eigen::MatrixXd;

namespace cpp_robotics {
    IMU_Estimator::IMU_Estimator(MotionModel* g, MeasurementModel* h) : g_(g), h_(h) {
        std::cout << "IMU estimator is created." << std::endl;
        state_ = MatrixXd::Zero(7, 1);
        state_(0, 0) = 1; // q = [1, 0, 0, 0], bias = 0
        covariance_ = 0.1 * MatrixXd::Identity(7, 7);
    }

    MatrixXd IMU_Estimator::state() { return state_; }
    MatrixXd IMU_Estimator::covariance() { return covariance_; }

    void IMU_Estimator::process(const Measurement& m) {
        if (prev_timestamp < 0) { prev_timestamp = m.timestamp; return; }
        double dt = m.timestamp - prev_timestamp;
        prev_timestamp = m.timestamp;

        predict(m, dt);
        normalize_quaternion(state_);
        update(m);
        normalize_quaternion(state_);
    }

    MatrixXd IMU_Estimator::normalize_quaternion(MatrixXd& s) {
        double norm = sqrt(s(0, 0)*s(0, 0) + s(1, 0)*s(1, 0) + s(2, 0)*s(2, 0) + s(3, 0)*s(3, 0));
        s(0, 0) /= norm;
        s(1, 0) /= norm;
        s(2, 0) /= norm;
        s(3, 0) /= norm;
        
        return s;
    }

    void IMU_Estimator::predict(const Measurement& u, double dt) {
        MatrixXd jF = g_->jF(state_, u, dt);
        state_ = g_->g(state_, u, dt); // using gyro to update state
        covariance_ = jF * covariance_ * jF.transpose() + g_->Q_;
    }

    void IMU_Estimator::update(const Measurement& z) {
        MatrixXd jH = h_->jH(state_);
        MatrixXd residual = z.acc.normalized() - h_->h(state_);
        MatrixXd K = covariance_ * jH.transpose() * (jH * covariance_ * jH.transpose() + h_->R_).inverse();
        covariance_ = (MatrixXd::Identity(state_.size(), state_.size()) - K * jH) * covariance_;
        state_ = state_ + K * residual;
    }

    IMU_Estimator::~IMU_Estimator() {};
};