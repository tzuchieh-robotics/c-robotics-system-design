#ifndef EXTENDED_PF_ESTIMATOR_HPP
#define EXTENDED_PF_ESTIMATOR_HPP

#include <iostream>
#include <vector>
#include <cmath>
#include <random>

#include "Eigen/Dense"
#include "Eigen/Geometry"
#include "Map.h"

using Eigen::Quaterniond;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using std::vector;

struct Particle {
    Particle(double x, double y, double theta, double w) : x(x), y(y), theta(theta), weight(w) {}
    double x;
    double y;
    double theta;
    double weight;
};

struct PFConfig {
    int N = 1000;
    double sigma_v = 0.05; // [m]
    double sigma_omega = 0.05; // [m]
    double resample_threshold = 0.5;
};

struct Measurement { // here assume we have n multiple tags in the environment
    double timestamp;
    int num_tags = 4;
    double var = 1;
    vector<Landmark> readings;
};

struct Control {
    double dt;
    double velocity;
    double omega;
};

namespace cpp_robotics {
    class PF {
    public:
        explicit PF(const PFConfig& config, const OccupancyMap& map, const vector<Landmark>& landmark) : config_(config), map_(map), landmark_(landmark) {
            std::cout << "Particle Filter is created." << std::endl;
        }
        ~PF();
        void sampling(const Control& u);
        void weighting(const Measurement& z);
        void resampling();

        void set_particles(const vector<Particle>& p) { particles = p; }
        const vector<Particle>& get_particles() { return particles; }
    private:
        PFConfig config_;
        const OccupancyMap& map_;
        std::mt19937 gen_;
        std::normal_distribution<double> n_{0.0, 1.0};
        const vector<Landmark>& landmark_;
        vector<Particle> particles;
    };
};

#endif