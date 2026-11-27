#ifndef EXTENDED_KALMAN_FILTER_EXTENDED_KALMAN_FILTER_HPP
#define EXTENDED_KALMAN_FILTER_EXTENDED_KALMAN_FILTER_HPP

#include <iostream>

#include "Eigen/Dense"

using Eigen::MatrixXd;
using std::vector;

namespace cpp_robotics {
    class EKF {
        public:
            EKF();
            ~EKF();

            void test();

            MatrixXd calculateRMSE(const vector<MatrixXd>& estimation,
                                   const vector<MatrixXd>& ground_truth);

            /*
            z: MatrixXd z(1, 2) - observation
            u: MatrixXd u(2, 1) - control input
            xEst: MatrixXd xEst(4, 1) - current state estimation
            PEst: MatrixXd PEst(4, 4) - current covariance estimation
            */

            void ekfEstimation(const MatrixXd& z, const MatrixXd& u,
                               MatrixXd& xEst, MatrixXd& PEst);


        private:
            void plotCovarianceEllipse(const MatrixXd& xEst, const MatrixXd& PEst);

            /*
            * @brief    Jacobian of Observation Model
            */
            MatrixXd jacobH(const MatrixXd& x);

            MatrixXd jacobF(const MatrixXd& x, const MatrixXd& u);

            MatrixXd observationModel(const MatrixXd& x);
            /*
            get observation
            */
            void observation(const MatrixXd& u, MatrixXd& xTrue, MatrixXd& z, MatrixXd& xd, MatrixXd& ud);

            MatrixXd motionModel(const MatrixXd& x, const MatrixXd& u);

            MatrixXd calcInput();

            double randn();

            MatrixXd Q_; // process noise
            MatrixXd R_; // measurement noise

            // Simulation parameter
            MatrixXd Qsim_;
            MatrixXd Rsim_;

            const double DT = 0.1;          // time tick [s]
            const double SIM_TIME = 50.0;   // simulation time [s]

            bool show_animation_ = true;

    }; // end of EKF class def
} // end of namespace

#endif // end of EXTENDED_KALMAN_FILTER_EXTENDED_KALMAN_FILTER_HPP
