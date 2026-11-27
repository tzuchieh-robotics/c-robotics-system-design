#ifndef EXTENDED_KALMAN_FILTER_EXTENDED_KALMAN_FILTER_HPP
#define EXTENDED_KALMAN_FILTER_EXTENDED_KALMAN_FILTER_HPP

#include <iostream>

#include "Eigen/Dense"

using Eigen::MatrixXd;
using std::vector;

struct MeasurementModel {
    virtual ~MeasurementModel() {};
    virtual MatrixXd h(const MatrixXd& x) = 0;
    virtual MatrixXd jH(const MatrixXd& x) = 0;
    virtual MatrixXd residual(const MatrixXd& x, const MatrixXd& z) = 0;
    MatrixXd R_;
};

struct MotionModel {
    virtual ~MotionModel() {};
    virtual MatrixXd jF(const MatrixXd& x, double dt) = 0;
    virtual MatrixXd g(const MatrixXd& x, const MatrixXd& u, double dt) = 0;
    MatrixXd Q_;
};

struct Measurement {
    double timestamp;
};

class Differential_drive : public MotionModel {
public:
    Differential_drive () {
        Q_ = MatrixXd(4, 4);
        Q_ << pow(0.1, 2), 0, 0, 0,
            0, pow(0.1, 2), 0, 0,
            0, 0, pow(0.1, 2), 0,
            0, 0, 0, pow(0.1, 2);
    }
    MatrixXd g(const MatrixXd& x, const MatrixXd& u, double dt) override {
        MatrixXd F(4, 4);
        F << 1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 0;
        MatrixXd B(4, 2);
        B << cos(x(2, 0))*dt, 0,
            sin(x(2, 0))*dt, 0,
            0, dt,
            1, 0;
        return F * x + B * u;
    }
    MatrixXd jF(const MatrixXd& x, double dt) override {
        double yaw = x(2, 0);
        double v = x(3, 0);
        MatrixXd f(4, 4);
        f << 1.0, 0.0, -dt * v * sin(yaw), dt * cos(yaw),
            0.0, 1.0, dt * v * cos(yaw), dt * sin(yaw),
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0;
        return f;
    }
};

class GPS_Model : public MeasurementModel {
public:
    GPS_Model() {
        R_ = MatrixXd(2, 2);
        R_ << pow(0.8, 2), 0,
            0, pow(0.8, 2);
    }
    MatrixXd h(const MatrixXd& x) override {
        return jH(x) * x;
    }
    MatrixXd jH(const MatrixXd& x) override {
        MatrixXd jH(2, 4);
        jH << 1, 0, 0, 0,
            0, 1, 0, 0;
        return jH;
    }
    MatrixXd residual(const MatrixXd& x, const MatrixXd& z) {
        MatrixXd zPred = h(x);
        MatrixXd res = z - zPred;
        return res;
    }
};


namespace cpp_robotics {
    class EKF {
    public:
        EKF(MotionModel* g, MeasurementModel* h);
        ~EKF();

        void predict(const MatrixXd& u);
        void update(const MatrixXd& z);

        MatrixXd get_state();
        MatrixXd get_covariance();
    
    private:
        double dt = 0.1; // [s]
        MatrixXd x_;
        MatrixXd P_;

        MotionModel* g_;
        MeasurementModel* h_;
    };
} // end of namespace

#endif // end of EXTENDED_KALMAN_FILTER_EXTENDED_KALMAN_FILTER_HPP
