#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
int main(int argc, char **argv) {
  if (argc != 2) return 2;
  double seconds = std::strtod(argv[1], nullptr);
  double nanoseconds = seconds * 1000000000LL;
  std::cout << std::setprecision(17) << "seconds=" << seconds << " ns_double=" << nanoseconds << " finite=" << std::isfinite(seconds) << std::endl;
  auto converted = static_cast<int64_t>(nanoseconds);
  std::cout << "int64_ns=" << converted << std::endl;
}
