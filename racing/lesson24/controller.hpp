#pragma once

#include "../lesson21/controller.hpp"

namespace ocl {
// One row of the MATLAB design: s, delta_ref, u_ff, K_y, K_psi, K_delta.
using GainRow = std::array<double, 6>;

class Tracker {
public:
    Tracker(Tuning tuning, const std::vector<Point>& path, std::vector<GainRow> schedule);
    void reset() noexcept { base_.reset(); }
    Match project(Observation obs) const;
    Command step(Observation obs, double target, double actual_wheel);

private:
    GainRow interpolate(double station) const;
    double heading_error(Match match, double yaw) const;
    struct Tangent { double s, yaw; };
    std::vector<Tangent> mid_;
    Controller base_;
    Limits angle_;
    std::vector<GainRow> schedule_;
};
}  // namespace ocl
