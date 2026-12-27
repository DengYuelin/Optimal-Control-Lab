#include "controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ocl {
Tracker::Tracker(Tuning tuning, const std::vector<Point>& path, std::vector<GainRow> schedule)
    : base_(tuning, path), angle_(tuning.angle), schedule_(std::move(schedule)) {
    // At a shared vertex two projections may be equally good. Use the
    // same continuous heading from either side, including across +/-pi.
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto& a = path[i-1];
        const auto& b = path[i];
        double yaw = std::atan2(b[2]-a[2], b[1]-a[1]);
        if (!mid_.empty()) {
            const double prev = mid_.back().yaw;
            yaw = prev + std::remainder(yaw-prev, 2*std::acos(-1.));
        }
        mid_.push_back({(b[0]+a[0])/2, yaw});
    }
    if (schedule_.empty() || schedule_.front()[0] > tuning.start ||
        schedule_.back()[0] < tuning.start)
        throw std::invalid_argument("Schedule does not cover the start");
    for (std::size_t i = 0; i < schedule_.size(); ++i) {
        for (double value : schedule_[i])
            if (!std::isfinite(value)) throw std::invalid_argument("Non-finite design value");
        if (i && schedule_[i][0] <= schedule_[i-1][0])
            throw std::invalid_argument("Schedule stations must increase");
    }
}

double Tracker::heading_error(Match match, double yaw) const {
    std::size_t j = match.segment;
    if (j && match.s < mid_[j].s) --j;
    double ref = mid_[j].yaw;
    if (j+1 < mid_.size()) {
        const auto& lo = mid_[j];
        const auto& hi = mid_[j+1];
        const double f = std::clamp((match.s-lo.s)/(hi.s-lo.s), 0., 1.);
        ref += f*(hi.yaw-lo.yaw);
    }
    constexpr double pi = 3.14159265358979323846;
    return yaw-ref-2*pi*std::floor((yaw-ref+pi)/(2*pi));
}

Match Tracker::project(Observation obs) const {
    Match m = base_.project(obs);
    m.epsi = heading_error(m, obs.yaw);
    return m;
}

GainRow Tracker::interpolate(double station) const {
    if (station <= schedule_.front()[0]) return schedule_.front();
    if (station >= schedule_.back()[0]) return schedule_.back();
    const auto hi = std::lower_bound(schedule_.begin(), schedule_.end(), station,
        [](const GainRow& row, double s) { return row[0] < s; });
    const auto& lo = *(hi-1);
    const double w = (station-lo[0])/((*hi)[0]-lo[0]);
    GainRow out{station};
    for (std::size_t j = 1; j < out.size(); ++j)
        out[j] = lo[j] + w*((*hi)[j]-lo[j]);
    return out;
}

Command Tracker::step(Observation obs, double target, double actual_wheel) {
    if (!std::isfinite(actual_wheel)) throw std::invalid_argument("Non-finite wheel angle");
    // Keep the same rear-axle projection and speed PI as 2.1. Replace only steering.
    Command cmd = base_.step(obs, target);
    cmd.match.epsi = heading_error(cmd.match, obs.yaw);
    const auto [s,ref,ff,ky,kpsi,kdelta] = interpolate(cmd.match.s);
    const double u = ff - ky*cmd.match.ey - kpsi*cmd.match.epsi - kdelta*(actual_wheel-ref);
    cmd.delta = std::clamp(u, angle_[0], angle_[1]);
    return cmd;
}
}  // namespace ocl
