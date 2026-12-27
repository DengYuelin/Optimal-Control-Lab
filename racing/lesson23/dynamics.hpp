#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace ocl {
struct TireModel {
    double lf{}, lr{}, mass{}, inertia{}, dt{}, min_speed{};
    std::array<double,2> stiffness{}, limit{};  // front and rear axle
};

struct LateralState {
    double vy = 0;
    double yaw_rate = 0;
};

// Parallel predictor only. Never feed simulated lateral states into the PID.
class Predictor {
public:
    Predictor(TireModel q, bool bounded) : p(q), saturate(bounded) {
        for (double x : {p.lf, p.lr, p.mass, p.inertia, p.dt, p.min_speed,
                         p.stiffness[0], p.stiffness[1], p.limit[0], p.limit[1]})
            if (!(x > 0) || !std::isfinite(x)) throw std::invalid_argument("Invalid model");
    }
    void reset() noexcept { state = {}; }

    // Return the motion during this interval, then keep the next state.
    LateralState step(double vx, double delta) {
        if (!std::isfinite(vx) || vx < 0 || !std::isfinite(delta))
            throw std::invalid_argument("Invalid forward speed or wheel angle");
        if (vx < p.min_speed) {
            double r = vx*std::tan(delta)/(p.lf+p.lr);
            state = {p.lr*r,r};
            return state;
        }
        const auto [vy,r] = state;
        const double af = delta-std::atan2(vy+p.lf*r,vx);
        const double ar = -std::atan2(vy-p.lr*r,vx);
        const double front = lateral(af,0)*std::cos(delta);
        const double rear = lateral(ar,1);
        state.vy += p.dt*((front+rear)/p.mass-vx*r);
        state.yaw_rate += p.dt*(p.lf*front-p.lr*rear)/p.inertia;
        return {vy,r};
    }

private:
    double lateral(double slip, int axle) const {
        const double f = p.stiffness[axle]*slip;
        const double cap = p.limit[axle];
        return saturate ? cap*std::tanh(f/cap) : f;
    }
    TireModel p;
    bool saturate;
    LateralState state;
};
}  // namespace ocl
