#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <pidstack/trapezoidal_profiler.hpp>

template <class T>
void run(int bits) {
  pidstack::TrapezoidalProfiler<T> profile({T(1.8), T(0.9)});
  profile.reset(T(-0.4), T(0.7));
  constexpr double goal[]{2.5, 2.5, 2.5, -0.3, -0.3, -0.3, 0.1, 0.1, 2.0, 2.0, 2.0, 2.0};
  constexpr double dt[]{0.03, 0.17, 0.2, 0.55, 0.1, 1.5, 0.03, 0.7, 0.2, 0.66, 1.4, 10.0};
  for (int i = 0; i < 12; ++i) {
    if (i == 8 && !profile.configure({T(2.4), T(1.3)})) std::abort();
    const auto r = profile.update(T(goal[i]), T(dt[i]));
    std::cout << bits << ',' << i << ',' << std::setprecision(17)
              << static_cast<double>(r.position) << ',' << static_cast<double>(r.velocity)
              << ',' << static_cast<double>(r.acceleration) << '\n';
  }
}
int main() { run<float>(32); run<double>(64); }
