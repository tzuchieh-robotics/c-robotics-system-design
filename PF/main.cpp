#include "PF.h"
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <vector>

using cpp_robotics::PF;

int main() {
    OccupancyMap map(200, 200, 0.05);   // 10m × 10m
    std::mt19937 gen(42);
    std::uniform_real_distribution<double> u10(0.0, 10.0);
    std::normal_distribution<double> n(0.0, 1.0);

    // 10 個 landmark
    std::vector<Landmark> landmarks;
    for (int i = 0; i < 3; i++) landmarks.push_back({i, u10(gen), u10(gen)});

    // 粒子均勻撒在地圖上
    PFConfig config;
    PF pf(config, map, landmarks);
    std::vector<Particle> init;
    for (int i = 0; i < config.N; i++)
        init.emplace_back(u10(gen), u10(gen), u10(gen) - 5.0, 1.0 / config.N);
    pf.set_particles(init);

    // 輸出給 plot_pf.py：step,kind,x,y  (L = landmark, T = 真值, P = 粒子)
    std::ofstream log("pf_log.csv");
    log << "step,kind,x,y\n";
    for (const auto& lm : landmarks) log << "-1,L," << lm.x << "," << lm.y << "\n";
    for (const auto& p : init) log << "-1,P," << p.x << "," << p.y << "\n";   // 初始粒子

    double x = 5.0, y = 2.5, th = 0.0;   // 真實位姿
    for (int k = 0; k < 300; k++) {
        // 真實運動：v = 0.5, omega = 0.2
        x += 0.5 * std::cos(th) * 0.1;
        y += 0.5 * std::sin(th) * 0.1;
        th += 0.2 * 0.1;

        // 帶雜訊的里程計
        Control u{0.1, 0.5 + 0.05 * n(gen), 0.2 + 0.05 * n(gen)};

        // landmark 在機器人座標系的位置 + 雜訊
        Measurement z;
        z.var = 0.5 * 0.5;   // 比實際雜訊 (0.1) 大，避免一步就塌成一點
        for (const auto& lm : landmarks) {
            double dx = lm.x - x, dy = lm.y - y;
            z.readings.push_back({lm.id,  std::cos(th) * dx + std::sin(th) * dy + 0.1 * n(gen),
                                         -std::sin(th) * dx + std::cos(th) * dy + 0.1 * n(gen)});
        }

        pf.sampling(u);
        pf.weighting(z);
        pf.resampling();

        log << k << ",T," << x << "," << y << "\n";
        if (k % 5 == 0)
            for (const auto& p : pf.get_particles()) log << k << ",P," << p.x << "," << p.y << "\n";
    }

    // 粒子平均當作估計
    double ex = 0, ey = 0;
    for (const auto& p : pf.get_particles()) { ex += p.x; ey += p.y; }
    ex /= config.N;
    ey /= config.N;

    std::cout << "true: " << x << " " << y << "\n";
    std::cout << "est : " << ex << " " << ey << "\n";
    return 0;
}
