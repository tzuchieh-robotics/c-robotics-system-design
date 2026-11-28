#include <iostream>
#include <cmath>
#include <limits>
#include <random>
#include <algorithm>
#include "PF.h"

#include "Eigen/Dense"

using Eigen::MatrixXd;

namespace cpp_robotics {

    void PF::sampling(const Control& u) {
        double dt = u.dt;
        for(int i = 0; i < particles.size(); i++) {
            double v = u.velocity + config_.sigma_v*n_(gen_);
            particles[i].x = particles[i].x + v*cos(particles[i].theta)*dt;
            particles[i].y = particles[i].y + v*sin(particles[i].theta)*dt;
            particles[i].theta = particles[i].theta + (u.omega + config_.sigma_omega*n_(gen_))*dt;
        }
    }

    void PF::weighting(const Measurement& z) {
        double total_weight = 0.0;
        double max_logw = -std::numeric_limits<double>::infinity();

        for(int i = 0; i < particles.size(); i++) {
            if(!map_.in_bound(particles[i].x, particles[i].y) || !map_.is_free(particles[i].x, particles[i].y)) {
                particles[i].weight = -std::numeric_limits<double>::infinity();
                continue;
            }
            double w = 0.0;
            for(int j = 0; j < landmark_.size(); j++) {
                double m_x = landmark_[j].x - particles[i].x;
                double m_y = landmark_[j].y - particles[i].y;
                double pred_x = cos(particles[i].theta)*m_x + sin(particles[i].theta)*m_y;
                double pred_y = -sin(particles[i].theta)*m_x + cos(particles[i].theta)*m_y;
                double delta_x = z.readings[j].x - pred_x;
                double delta_y = z.readings[j].y - pred_y;
                double diff = delta_x*delta_x + delta_y*delta_y;
                w -= 0.5 * diff / z.var;
            }
            particles[i].weight = w;
            max_logw = std::max(max_logw, w);
        }
        for(int i = 0; i < particles.size(); i++) {
            particles[i].weight = std::exp(particles[i].weight - max_logw);
            total_weight += particles[i].weight;
        }
        for(int i = 0; i < particles.size(); i++) particles[i].weight /= total_weight;
    }

    void PF::resampling() {
        std::uniform_real_distribution<double> u(0.0, 1.0 / config_.N);
        double r = u(gen_);
        double accumulated_weight = 0.0;
        std::vector<Particle> new_particles;
        new_particles.reserve(config_.N);
        int count = 0;
        for(int i = 0; i < config_.N; i++) {
            accumulated_weight += particles[i].weight;
            while(r < accumulated_weight && i < config_.N) {
                r += 1.0/config_.N;
                new_particles.push_back(particles[i]);
                new_particles.back().weight = 1.0/config_.N;
            }
        }
            
        std::swap(particles, new_particles);
    }

    PF::~PF() {};
};