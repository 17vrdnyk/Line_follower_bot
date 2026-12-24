// Read one sensor mask per 5 ms and output a 20 Hz trace for the dashboard test.
#include <iostream>
#include "../LineFollower/Controller.h"
int main() {
  lfr::Controller controller;
  lfr::Settings s;
  int base, mask;
  if (!(std::cin >> s.kp >> s.ki >> s.kd >> base)) return 1;
  s.base = base;
  for (int t=0; std::cin >> mask; t+=5) {
    auto f = controller.step(t, mask, 8, s);
    if (t % 50 == 0)
      std::cout << f.error << ' ' << f.left << ' ' << f.right << ' ' << int(f.mode) << '\n';
  }
}
