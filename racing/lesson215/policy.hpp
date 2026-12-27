#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

// Deterministic SAC actor: the control loop needs neither critic nor Python.
namespace ocl::sac {
class Policy {
    static constexpr std::size_t n = 64;
    template<std::size_t N> using Vec = std::array<double, N>;
    Vec<10> center_{}, scale_{};
    Vec<2> mid_{}, half_{};
    Vec<10*n> w1_{};
    Vec<n*n> w2_{};
    Vec<n*4> w3_{};
    Vec<n> b1_{}, b2_{};
    Vec<4> b3_{};

    template<std::size_t N>
    static void read(std::istream& file, Vec<N>& dest) {
        for (double& value : dest) {
            float f;
            if (!(file >> f) || !std::isfinite(f))
                throw std::invalid_argument("Missing or non-finite SAC parameter");
            value = f;  // JAX training weights are float32.
        }
    }

    template<std::size_t I, std::size_t O>
    static Vec<O> dense(const Vec<I>& x, const Vec<I*O>& w, Vec<O> y, bool relu) {
        for (std::size_t i=0; i<I; ++i)
            for (std::size_t j=0; j<O; ++j)
                y[j] += x[i] * w[i*O + j];
        if (relu) for (double& v : y) v = std::max(0., v);
        return y;
    }

public:
    explicit Policy(const std::string& filename) {
        std::ifstream file(filename);
        std::string format;
        std::size_t width;
        if (!(file >> format >> width) || format != "OCL_SAC_1" || width != n)
            throw std::invalid_argument("Expected OCL_SAC_1 with two 64-unit layers: "+filename);
        read(file, center_); read(file, scale_); read(file, mid_); read(file, half_);
        read(file, w1_); read(file, b1_); read(file, w2_); read(file, b2_);
        read(file, w3_); read(file, b3_);
        for (double s : scale_)
            if (!(s>0)) throw std::invalid_argument("Expected positive observation scales");
        if (file >> format) throw std::invalid_argument("Unexpected trailing parameters");
    }

    // Positive ey, heading and curvature point left. Preview at
    // s + [0, .3, .6, 1, 1.6, 2.4] m along the map, in rad/m.
    std::array<double, 2> step(double ey, double epsi, double vx, double wheel,
                               const std::array<double,6>& curvature) const {
        Vec<10> x{ey, epsi, vx, wheel};
        std::copy(curvature.begin(), curvature.end(), x.begin()+4);
        for (std::size_t i=0; i<x.size(); ++i) {
            if (!std::isfinite(x[i])) throw std::invalid_argument("Invalid SAC observation");
            x[i] = (x[i]-center_[i])/scale_[i];
        }
        const auto first = dense(x, w1_, b1_, true);
        const auto second = dense(first, w2_, b2_, true);
        const auto out = dense(second, w3_, b3_, false);
        // No action noise in evaluation: use the first two outputs (means).
        return {std::clamp(mid_[0]+half_[0]*std::tanh(out[0]), -.466, .434),
                std::clamp(mid_[1]+half_[1]*std::tanh(out[1]), -10., 10.)};
    }
};
}  // namespace ocl::sac
