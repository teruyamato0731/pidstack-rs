#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <pidstack/controller.hpp>
#include <pidstack/trapezoidal_profiler.hpp>

template <class T>
struct Ff {
  pidstack::ProfileReference<T> reference{};
  void set_reference(const pidstack::ProfileReference<T>& r) noexcept { reference = r; }
  void reset() noexcept { reference = {}; }
  T operator()(T, T) noexcept {
    return T(0.4) * reference.velocity + T(0.1) * reference.acceleration;
  }
};

template <class T>
void run(int bits) {
  using namespace pidstack;
  using C = Controller<T, AntiWindup::partial_integration, OutputRate::slew,
                       Ff<T>, TrapezoidalProfiler<T>>;
  ControllerConfig<T, OutputRate::slew> config{
      PidConfig<T>{T(1.3), T(0.4), T(0.2), T(0.7), T(0.3), T(0.05)},
      Range<T>{T(-0.8), T(1.2)}, RateLimiterConfig<T>{T(1.1), T(1.7)}};
  C controller(config, Ff<T>{}, TrapezoidalProfiler<T>{{T(1.8), T(0.9)}});
  controller.reset(T(2.5), T(-0.4), T(0.0), T(0.7));
  constexpr double goals[]{2.5,2.5,2.5,-0.3,-0.3,-0.3,0.1,0.1,2.0,2.0,2.0,2.0};
  constexpr double dt[]{0.03,0.17,0.2,0.55,0.1,1.5,0.03,0.7,0.2,0.66,1.4,10.0};
  constexpr double measurements[]{-0.3,-0.1,0.0,0.2,0.25,0.1,-0.1,-0.2,-0.15,0.0,0.8,1.7};
  for (int i = 0; i < 12; ++i) {
    if (i == 8) {
      config.output_bounds = Range<T>{T(-0.5), T(0.7)};
      config.pid.ki = T(0.2);
      config.output_rate = RateLimiterConfig<T>{T(1.4), T(2.2)};
      if (!controller.configure(config)) std::abort();
      if (!controller.profiler().configure({T(2.4), T(1.3)})) std::abort();
    }
    controller.set_target(T(goals[i]));
    const auto u = controller.update(T(measurements[i]), T(dt[i]));
    const auto r = controller.profiler().reference();
    std::cout << bits << ',' << i << ',' << std::setprecision(17)
              << static_cast<double>(u) << ',' << static_cast<double>(r.position)
              << ',' << static_cast<double>(r.velocity) << ',' << static_cast<double>(r.acceleration) << '\n';
  }
}
int main() { run<float>(32); run<double>(64); }
