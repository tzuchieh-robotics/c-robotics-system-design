#include <iostream>
#include <random>
#include "EKF.h"

#include "Eigen/Dense"

using Eigen::MatrixXd;

namespace cpp_robotics {
    EKF::EKF(MotionModel* g, MeasurementModel* h) : g_(g), h_(h) {
        x_ = MatrixXd(4, 1);
        x_ << 0, 0, 0, 0;
        P_ = MatrixXd(4, 4);
        P_ << pow(1.0, 2), 0, 0, 0,
            0, pow(1.0, 2), 0, 0,
            0, 0, pow(1.0, 2), 0,
            0, 0, 0, pow(0.1, 2);
    }
    
    void EKF::predict(const MatrixXd& u) {
        MatrixXd jF = g_->jF(x_, dt);
        x_ = g_->g(x_, u, dt); // motion update in motion model
        P_ = jF * P_ * jF.transpose() + g_->Q_; // covariance update
    }
    void EKF::update(const MatrixXd& z) {
        MatrixXd jH = h_->jH(x_);
        MatrixXd K = P_ * jH.transpose() * (jH * P_ * jH.transpose() + h_->R_).inverse();
        MatrixXd residual = h_->residual(x_, z);
        P_ = (MatrixXd::Identity(x_.size(), x_.size()) - K * jH) * P_;
        x_ = x_ + K * residual;
    }
    MatrixXd EKF::get_state() { return x_; }
    MatrixXd EKF::get_covariance() { return P_; }
    EKF::~EKF() {};
}