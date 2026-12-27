#include "policy.hpp"
#include <iostream>
#include <iomanip>
#include <limits>

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    try {
        const ocl::sac::Policy policy(argv[1]);
        try {
            policy.step(std::numeric_limits<double>::infinity(), 0, 0, 0, {});
            return 2;
        } catch (const std::invalid_argument&) {}
        std::cout << std::setprecision(17);
        double ey, epsi, vx, wheel;
        std::array<double,6> curvature;
        while (std::cin >> ey >> epsi >> vx >> wheel) {
            for (double& k : curvature) if (!(std::cin >> k)) return 3;
            const auto u = policy.step(ey, epsi, vx, wheel, curvature);
            std::cout << u[0] << " " << u[1] << "\n";
        }
        return std::cin.eof()?0:4;
    } catch (const std::exception& err) {
        std::cerr << err.what() << "\n";
        return 5;
    }
}
