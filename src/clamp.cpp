#include "gnc/math/clamp.hpp"

namespace gnc::math {

double clamp(double value, double lower, double upper)
{
    if (value < lower) {
        return lower;
    }

    if (value > upper) {
        return upper;
    }

    return value;
}

}