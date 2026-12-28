// RCA2 exploration. No pose, reference, lap counter or map in this interface.
#include <algorithm>
#include <array>
#include <cmath>

namespace {
constexpr int beams = 216;
constexpr double arm = .39137, length = .256;
constexpr double fov = 4.7, step = fov * 5 / 1079;
constexpr double brake = 2., reaction = .20, reserve = .35;
struct Point { double x, y; };
struct Arc { double score, sight; };

Arc evaluate(double delta, double previous, const double* ranges,
             const std::array<Point, beams>& hits) {
    const double curvature = std::tan(delta)/length;
    double score = -1.1*std::abs(delta)-1.6*std::abs(delta-previous);
    double sight = 0.;
    for (int i=1; i<=36; ++i) {
        const double d = .10*i;
        const double yaw = curvature*d;
        if (std::abs(yaw)>1.65) break;
        const double x = std::abs(curvature)<1e-8 ? d : std::sin(yaw)/curvature;
        const double y = std::abs(curvature)<1e-8 ? 0. : (1-std::cos(yaw))/curvature;
        // The scanner is ahead of the rear axle. Do not extrapolate beyond
        // a visible wall even if a gap between discrete endpoints looks open.
        if (d>=.6) {
            const int b = int(std::round((std::atan2(y,x-arm)+fov/2)/step));
            if (b<0 || b>=beams || std::hypot(x-arm,y)>ranges[b]) break;
        }
        double nearest2 = 1.;
        for (const auto& p : hits) {
            const double dx = p.x-x, dy = p.y-y;
            nearest2 = std::min(nearest2,dx*dx+dy*dy);
        }
        if (nearest2 < .27*.27) break;
        const double clearance = std::sqrt(nearest2);
        score += .1*(.45+clearance)*(d<=2. ? 1. : .32);
        sight = d;
    }
    return {score, sight};
}
} // namespace

// 0: centering. 1: fixed arcs. 2: capped arcs. 3: ablate bearing preference.
// The caller retains the previous command. Reject malformed packets explicitly.
extern "C" int explore(int mode, const double* ranges, int n, double speed,
                       double previous, double cruise, double* out) {
    if (mode<0 || mode>3 || !ranges || !out || n!=beams || !std::isfinite(speed)
        || !std::isfinite(previous) || !std::isfinite(cruise) || cruise<=0.) return -1;
    std::array<Point, beams> hits;
    double sx=0., sy=0.;
    for (int i=0; i<beams; ++i) {
        if (!std::isfinite(ranges[i]) || ranges[i]<=0.) return -2;
        const double a = -fov/2+i*step;
        hits[i] = {arm+ranges[i]*std::cos(a),ranges[i]*std::sin(a)};
        if (std::abs(a)<1.55) {
            const double w = std::pow(std::min(ranges[i],5.),3.);
            sx += w*std::cos(a);
            sy += w*std::sin(a);
        }
    }
    double wanted = std::clamp(.30*std::atan2(sy,sx),-.4,.4);
    Arc best = evaluate(wanted,previous,ranges,hits);
    if (mode!=0) {
        const double bearing = wanted;
        best.score = -1e9;
        for (int i=-20; i<=20; ++i) {
            const double candidate = .02*i;
            auto a = evaluate(candidate,previous,ranges,hits);
            if (mode!=3) a.score -= 7.*std::abs(candidate-bearing);
            if (a.score>best.score) { best=a; wanted=candidate; }
        }
    }
    const double available = std::max(0.,best.sight-reserve);
    const double cap = std::sqrt(brake*brake*reaction*reaction+2*brake*available)-brake*reaction;
    const double ref = mode>=2 ? std::min(cruise,cap) : cruise;
    const double steer = previous+.60*(wanted-previous);
    out[0]=steer;
    out[1]=std::clamp(6.*(ref-speed),-4.,3.);
    out[2]=wanted;
    out[3]=best.sight;
    out[4]=cap;
    out[5]=ref;
    return 0;
}
