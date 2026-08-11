#include <cassert>

#include "gnc/math/clamp.hpp"

int main()
{
    assert(gnc::math::clamp(0.5, -1.0, 1.0) == 0.5);
    assert(gnc::math::clamp(2.0, -1.0, 1.0) == 1.0);
    assert(gnc::math::clamp(-2.0, -1.0, 1.0) == -1.0);

    return 0;
}