#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace ocl {
using Limits = std::array<double, 2>;
using Point = std::array<double, 3>;  // s, x, y [m], in direction of travel

struct Tuning {
    std::array<double, 3> steering; // Kp, Ki, Kd
    std::array<double, 2> speed;    // Kp, Ki
    Limits angle, acceleration;
    double lr, period, start;
};

struct Observation {
    double x, y, yaw, vx; // centre of gravity, m, rad, m/s
};

struct Match {
    double s, ey, epsi;
    std::size_t segment;
};

struct Command {
    Match match;
    double delta, acceleration; // steering target [rad], acceleration [m/s^2]
};

// Fixed-rate, allocation-free step. No simulator objects or Python headers.
class Controller {
public:
    Controller(Tuning tuning, const std::vector<Point>& path);
    void reset() noexcept;
    // Read-only state after step(), for cross-language replay only.
    std::array<double, 3> memory() const noexcept { return {lateral_, speed_, previous_}; }
    Match project(Observation obs) const;  // read-only, also for scoring
    Command step(Observation obs, double target);

private:
    struct Segment { double s, x, y, ds, tx, ty; };
    Tuning p_;
    std::vector<Segment> path_;
    std::size_t start_ = 0, last_ = 0;
    double lateral_ = 0, speed_ = 0, previous_ = 0;
    bool first_ = true;
};
}  // namespace ocl
