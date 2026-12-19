// lowpass: first-order low-pass filter for gyro data (Chapter 3, section 3.4).
// Usage: ./lowpass input.csv output.csv [cutoff_Hz]
// Input columns: time_s, gyro_raw_rads, ... (header line first). Output: time_s, raw, filtered.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

struct Sample {
    double t_s;
    double raw;
};

// One filter step: move the output a fraction alpha of the way towards the new input.
double lowpass_step(double y_prev, double x, double alpha) {
    return y_prev + alpha * (x - y_prev);
}

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: lowpass input.csv output.csv [cutoff_Hz]\n";
        return 1;
    }
    const double fc_Hz = (argc > 3) ? std::stod(argv[3]) : 20.0;

    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "cannot open " << argv[1] << "\n";
        return 1;
    }
    std::vector<Sample> data;
    std::string line;
    std::getline(in, line);                      // skip the header
    while (std::getline(in, line)) {
        std::stringstream ss(line);
        std::string a, b;
        std::getline(ss, a, ',');
        std::getline(ss, b, ',');
        data.push_back({std::stod(a), std::stod(b)});
    }
    if (data.size() < 2) {
        std::cerr << "need at least two samples\n";
        return 1;
    }

    const double dt_s = data[1].t_s - data[0].t_s;           // sample period
    const double rc_s = 1.0 / (2.0 * M_PI * fc_Hz);          // filter time constant
    const double alpha = dt_s / (rc_s + dt_s);

    std::ofstream out(argv[2]);
    out << "time_s,raw_rads,filtered_rads\n";
    double y = data[0].raw;                                  // start at the first reading
    for (const Sample& s : data) {
        y = lowpass_step(y, s.raw, alpha);
        out << s.t_s << ',' << s.raw << ',' << y << '\n';
    }
    std::printf("samples %zu, rate %.0f Hz, cutoff %.1f Hz, alpha %.4f\n",
                data.size(), 1.0 / dt_s, fc_Hz, alpha);
    return 0;
}
