#include "controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ocl {
namespace {
constexpr double pi = 3.14159265358979323846;

template <class Range>
bool finite(const Range& values) {
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

// Conditional integration, including the trial integral in the saturation test.
double limited(double base, double error, double ki, double dt, Limits limits, double& integral) {
    const double trial = integral + dt * error;
    const double u = base + ki * trial;
    if (!((u > limits[1] && error > 0) || (u < limits[0] && error < 0)))
        integral = trial;
    return std::clamp(base + ki * integral, limits[0], limits[1]);
}
}  // namespace

Controller::Controller(Tuning tuning, const std::vector<Point>& path) : p_(tuning) {
    if (!finite(p_.steering) || !finite(p_.speed) || !finite(p_.angle) ||
        !finite(p_.acceleration) || p_.angle[0] >= p_.angle[1] ||
        p_.acceleration[0] >= p_.acceleration[1] || !(p_.period > 0) || !(p_.lr > 0) ||
        !std::isfinite(p_.period) || !std::isfinite(p_.lr) || !std::isfinite(p_.start))
        throw std::invalid_argument("Invalid tuning");
    if (path.size() < 2 || path.front()[0] > p_.start || path.back()[0] <= p_.start)
        throw std::invalid_argument("Path does not span the start");
    for (std::size_t j = 0; j + 1 < path.size(); ++j) {
        const auto [s,x,y] = path[j];
        const auto [next,xx,yy] = path[j+1];
        const double ds = next - s;
        if (!finite(path[j]) || !finite(path[j+1]) || ds <= 0 ||
            std::abs(std::hypot(xx-x,yy-y) - ds) > 1e-7)
            throw std::invalid_argument("Expected a metric centreline with increasing s");
        if (s <= p_.start) start_ = j;
        path_.push_back({s,x,y,ds,(xx-x)/ds,(yy-y)/ds});
    }
    reset();
}

void Controller::reset() noexcept {
    last_ = start_;
    lateral_ = speed_ = previous_ = 0;
    first_ = true;
}

Match Controller::project(Observation obs) const {
    if (!finite(std::array{obs.x,obs.y,obs.yaw,obs.vx}))
        throw std::invalid_argument("Non-finite observation");
    const double x = obs.x - p_.lr * std::cos(obs.yaw);
    const double y = obs.y - p_.lr * std::sin(obs.yaw);
    const auto end = std::min(path_.size(), last_ + 6);
    double best = std::numeric_limits<double>::infinity();
    Match out{};
    for (std::size_t j = last_ > 5 ? last_-5 : 0; j < end; ++j) {
        const auto& q = path_[j];
        const double dx = x-q.x, dy = y-q.y;
        const double u = std::clamp(dx*q.tx + dy*q.ty, 0.0, q.ds);
        const double rx = dx-u*q.tx, ry = dy-u*q.ty;
        const double d2 = rx*rx + ry*ry;
        if (d2 >= best) continue;
        best = d2;
        const double side = q.tx*dy - q.ty*dx;
        const double yaw = obs.yaw - std::atan2(q.ty,q.tx);
        out = {q.s+u, ((side>0)-(side<0))*std::sqrt(d2),
               yaw - 2*pi*std::floor((yaw+pi)/(2*pi)), j};
    }
    if (!std::isfinite(best)) throw std::invalid_argument("Invalid projection");
    return out;
}

Command Controller::step(Observation obs, double target) {
    if (!std::isfinite(target)) throw std::invalid_argument("Non-finite target");
    const auto m = project(obs);
    const double e = -m.ey, ev = target-obs.vx;
    const auto [kp,ki,kd] = p_.steering;
    const double rate = first_ ? 0 : (e-previous_)/p_.period;
    const double delta = limited(kp*e + kd*rate, e, ki, p_.period, p_.angle, lateral_);
    const double accel = limited(p_.speed[0]*ev, ev, p_.speed[1], p_.period,
                                 p_.acceleration, speed_);
    previous_ = e;
    first_ = false;
    last_ = m.segment;
    return {m, delta, accel};
}
}  // namespace ocl
