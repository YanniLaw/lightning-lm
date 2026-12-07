#ifndef LIGHTNING_UTILS_TIC_TOC_H_
#define LIGHTNING_UTILS_TIC_TOC_H_

#include <chrono>
#include <ratio>

namespace lightning {

// Measures elapsed time in milliseconds from a steady-clock start time.
class TicToc {
 public:
  TicToc() = default;
  explicit TicToc(std::chrono::steady_clock::time_point start_time)
      : start_time_(start_time) {}

  void tic() { start_time_ = std::chrono::steady_clock::now(); }

  double toc() const {
    const auto elapsed = std::chrono::steady_clock::now() - start_time_;
    return std::chrono::duration<double, std::milli>(elapsed).count();
  }

 private:
  std::chrono::steady_clock::time_point start_time_ =
      std::chrono::steady_clock::now();
};

}  // namespace lightning

#endif  // LIGHTNING_UTILS_TIC_TOC_H_
