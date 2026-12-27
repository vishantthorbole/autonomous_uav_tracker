#include "pid_controller.hpp"
#include <iostream>
int main()
{
    PIDController pd(2.0f, 0.5f, 0.1f, -10.0f, 10.0f, 5.0f);
    std::cout << "dt=0:" << pd.compute(1.0f, 0.0f) << '\n';
    std::cout << "first_run:" << pd.compute(1.0f, 0.1f) << '\n';
    std::cout << "maX_clamp:" << pd.compute(100.0f, 0.1f) << '\n';
    std::cout << "min_clamp:" << pd.compute(-100.0f, 0.1f) << '\n';
    pd.reset();
    std::cout << "after reset:" << pd.compute(1.0f, 0.1f) << '\n';
    return 0;
}