#include "lap_plan.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

template<std::size_t N>
static std::vector<std::array<double,N>> read(const char* file) {
    std::ifstream in(file);
    std::vector<std::array<double,N>> values;
    std::string row;
    if (!in) throw std::runtime_error("Could not open CSV");
    while (std::getline(in,row)) {
        std::replace(row.begin(),row.end(),',',' ');
        std::istringstream cols(row);
        std::array<double,N> v;
        for (auto& item : v)
            if (!(cols>>item) || !std::isfinite(item)) throw std::runtime_error("Invalid CSV");
        if (!(cols>>std::ws).eof()) throw std::runtime_error("Too many CSV columns");
        values.push_back(v);
    }
    return values;
}

static void self_test() {
    // Counterclockwise circle: all offsets should be outward (right),
    // curvature positive, and the lower-grip speed strictly smaller.
    std::vector<ocl::RoadSection> circle;
    for (int i=0;i<128;++i) {
        const double a = 2*std::acos(-1.)*i/128;
        circle.push_back({2*std::cos(a),2*std::sin(a),1.,1.});
    }
    const auto normal = ocl::lap_plan(circle,.75,5.);
    const auto wet = ocl::lap_plan(circle,.4,5.);
    for (std::size_t i=0;i<circle.size();++i) {
        const auto [d,v,k] = normal[i];
        if (!(d<0 && d>=-.4 && k>0 && wet[i][1]<v &&
              std::abs(v*v*k-.75*9.81*.76)<1e-9 &&
              wet[i][0]==d && wet[i][2]==k))
            throw std::runtime_error("Incorrect circle plan");
    }
    circle[0][2] = .1;
    try { ocl::lap_plan(circle,.75); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Narrow corridor accepted");
}

int main(int argc, char** argv) {
    try {
        self_test();
        if (argc==1) return 0;
        if (argc<4 || argc>6)
            throw std::runtime_error("usage: check29 map.csv plan.csv mu [cap [use]]");
        const auto plan = ocl::lap_plan(read<4>(argv[1]),std::stod(argv[3]),
            argc>4?std::stod(argv[4]):3.4,argc>5?std::stod(argv[5]):.76);
        const auto expected = read<3>(argv[2]);
        if (plan.size()!=expected.size()) throw std::runtime_error("Different lap lengths");
        double diff = 0;
        for (std::size_t i=0;i<plan.size();++i)
            for (int j=0;j<3;++j) {
                const double e = std::abs(plan[i][j]-expected[i][j]);
                if (!(e<1e-8)) throw std::runtime_error("MATLAB mismatch at row "+std::to_string(i+1));
                diff = std::max(diff,e);
            }
        std::cout << "PASS " << plan.size() << " stations, max difference " << diff << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
