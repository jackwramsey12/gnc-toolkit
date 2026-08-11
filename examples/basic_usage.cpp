#include <iostream>

#include "gnc/math/clamp.hpp"

int main()
{
    double command = 1.5;

    double limited_command = gnc::math::clamp(
        command,
        -1.0,
        1.0
    );

    std::cout << "Original command: " << command << '\n';
    std::cout << "Limited command: " << limited_command << '\n';

    return 0;
}
