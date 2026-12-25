#include <cstdlib>
#include <iomanip>
#include <iostream>

#include <pidstack/pid.hpp>

template <class T, pidstack::AntiWindup Aw>
void run(bool ff) {
  using namespace pidstack;
  PidConfig<T> config{T(1.7), T(0.8), T(0.13), T(0.65), T(0.25), T(0.08)};
  Pid<T, Aw> pid(config);
  pid.reset(T(-0.2), T(0.15));

  constexpr double target[]{0.3, 1.4, 1.4, -1.0, -0.7, 0.8, 0.0, 0.1, 0.0, 0.0};
  constexpr double measurement[]{0.18, 0.2, 0.7, 0.6, -0.1, -0.3, 0.4, 0.1, 0.0, 0.0};
  constexpr double dt[]{0.01, 0.05, 0.1, 0.017, 0.4, 0.2, 0.03, 0.12, 0.2, 0.1};
  constexpr double feedforward[]{0.3, 0.1, -0.1, -0.3, 0.3, 0.4, -0.2, 0.0, 0.1, 0.0};

  for (int i = 0; i < 10; ++i) {
    if (i == 5) {
      config.kp = T(0.9);
      config.ki = T(0.2);
      config.gamma = T(0);
      config.tau_d = T(0.2);
      if (!pid.configure(config)) std::abort();
    } else if (i == 8) {
      config.ki = T(0);
      if (!pid.configure(config)) std::abort();
    }

    const Range<T> bounds = i == 6 ? Range<T>{} : Range<T>{T(-0.65), T(0.7)};
    const auto u =
        ff ? detail::PidAccess::update_with_feedforward(
                 pid, T(target[i]), T(measurement[i]), T(dt[i]), bounds,
                 T(feedforward[i]))
           : pid.update(T(target[i]), T(measurement[i]), T(dt[i]), bounds);
    std::cout << std::setprecision(17) << static_cast<double>(u) << ", ";
  }
  std::cout << '\n';
}

int main() {
  run<double, pidstack::AntiWindup::none>(false);
  run<double, pidstack::AntiWindup::partial_integration>(false);
  run<double, pidstack::AntiWindup::partial_integration>(true);
  run<float, pidstack::AntiWindup::none>(false);
  run<float, pidstack::AntiWindup::partial_integration>(false);
  run<float, pidstack::AntiWindup::partial_integration>(true);
}
