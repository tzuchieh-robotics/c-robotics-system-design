#ifndef EXTENDED_IMU_ESTIMATOR_HPP
#define EXTENDED_IMU_ESTIMATOR_HPP

#include <iostream>
#include <vector>
#include <cmath>

#include "Eigen/Dense"
#include "Eigen/Geometry"

using Eigen::Quaterniond;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using std::vector;

struct Measurement {
    double timestamp;
    MatrixXd acc = MatrixXd(3, 1); // x, y, z (right-handed coordinate)
    MatrixXd gyro = MatrixXd(3, 1); // pitch, roll, yaw rate (NED coordinate)
};

struct MotionModel {
    virtual ~MotionModel() = default;
    MatrixXd Q_;
    virtual MatrixXd g(MatrixXd& s, const Measurement& u, double dt) = 0;
    virtual MatrixXd jF(const MatrixXd& s, const Measurement& u, double dt) = 0;
};


struct MeasurementModel {
    virtual ~MeasurementModel() = default;
    MatrixXd R_;
    virtual MatrixXd jH(const MatrixXd& s) = 0;
    virtual MatrixXd h(const MatrixXd& s) = 0;
};

class gyro_model : public MotionModel {
public:
    gyro_model(double q_std, double bias_std) {
        Q_ = MatrixXd::Zero(7, 7);
        for(int i = 0; i < 4; i++) Q_(i, i) = pow(q_std, 2);
        for(int i = 4; i < 7; i++) Q_(i, i) = pow(bias_std, 2);
    }
    MatrixXd g(MatrixXd& s, const Measurement& u, double dt) override {
        MatrixXd F(7, 7);
        MatrixXd B(7, 3);
        double q0 = s(0, 0);
        double q1 = s(1, 0);
        double q2 = s(2, 0);
        double q3 = s(3, 0);

        F << 1, 0, 0, 0, 0, 0, 0,
            0, 1, 0, 0, 0, 0, 0,
            0, 0, 1, 0, 0, 0, 0,
            0, 0, 0, 1, 0, 0, 0,
            0, 0, 0, 0, 1, 0, 0,
            0, 0, 0, 0, 0, 1, 0,
            0, 0, 0, 0, 0, 0, 1;
        
        MatrixXd omega(3, 1);
        omega(0, 0) = u.gyro(0, 0) - s(4, 0);
        omega(1, 0) = u.gyro(1, 0) - s(5, 0);
        omega(2, 0) = u.gyro(2, 0) - s(6, 0);
        
        dt *= 0.5;
        B << -q1*dt, -q2*dt, -q3*dt,
            q0*dt, -q3*dt, q2*dt,
            q3*dt, q0*dt, -q1*dt,
            -q2*dt, q1*dt, q0*dt,
            0, 0, 0,
            0, 0, 0,
            0, 0, 0;

        return F * s + B * omega;
    }
    MatrixXd jF(const MatrixXd& s, const Measurement& u, double dt) override {
        double q0 = s(0, 0), q1 = s(1, 0), q2 = s(2, 0), q3 = s(3, 0);
        double wx = u.gyro(0, 0) - s(4, 0);
        double wy = u.gyro(1, 0) - s(5, 0);
        double wz = u.gyro(2, 0) - s(6, 0);
        double h = 0.5 * dt;

        MatrixXd J(7, 7);
        J <<    1,  -h*wx, -h*wy, -h*wz,   h*q1,  h*q2,  h*q3,
            h*wx,      1,  h*wz, -h*wy,  -h*q0,  h*q3, -h*q2,
            h*wy,  -h*wz,     1,  h*wx,  -h*q3, -h*q0,  h*q1,
            h*wz,   h*wy, -h*wx,     1,   h*q2, -h*q1, -h*q0,
                0,      0,     0,     0,      1,     0,     0,
                0,      0,     0,     0,      0,     1,     0,
                0,      0,     0,     0,      0,     0,     1;
        return J;
    }
};

class acc_model : public MeasurementModel {
public:
    acc_model(double r) {
        R_ = r * MatrixXd::Identity(3, 3);
    }
    MatrixXd h(const MatrixXd& s) override {
        Quaterniond q(s(0,0), s(1,0), s(2,0), s(3,0));   // 順序是 w, x, y, z
        Matrix3d R = q.toRotationMatrix();
        MatrixXd gravity(3, 1);
        gravity << 0, 0, 1; // NED
        MatrixXd new_dir = R.transpose() * gravity; // turn to body frame
        return new_dir;
    }
    MatrixXd jH(const MatrixXd& s) override {
        double q0 = s(0, 0), q1 = s(1, 0), q2 = s(2, 0), q3 = s(3, 0);

        MatrixXd H(3, 7);
        H << -2*q2,  2*q3, -2*q0,  2*q1,  0, 0, 0,
            2*q1,  2*q0,  2*q3,  2*q2,  0, 0, 0,
            2*q0, -2*q1, -2*q2,  2*q3,  0, 0, 0;
        return H;
    }
};


namespace cpp_robotics {
    class IMU_Estimator {
    public:
        IMU_Estimator(MotionModel* , MeasurementModel*);
        ~IMU_Estimator();

        void process(const Measurement& m);
        void predict(const Measurement& u, double dt);
        void update(const Measurement& z);

        MatrixXd state();
        MatrixXd covariance();

    private:
        MatrixXd state_;
        MatrixXd covariance_;

        MotionModel* g_;
        MeasurementModel* h_;

        double prev_timestamp = -1;

        MatrixXd normalize_quaternion(MatrixXd& s);
    };
};

#endif