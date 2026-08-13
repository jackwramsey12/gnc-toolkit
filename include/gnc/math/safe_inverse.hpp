#pragma once

#include <optional>

#include "gnc/math/linalg.hpp"

namespace gnc::math {

// Returns the inverse of `m`, or std::nullopt if `m` is singular or
// numerically ill-conditioned (per Eigen::FullPivLU's default
// invertibility threshold). Never asserts, throws, or returns an
// unchecked result the way Eigen's own Matrix::inverse() does.
template <int N>
std::optional<Matrix<N, N>> safe_inverse(const Matrix<N, N>& m)
{
    Eigen::FullPivLU<Matrix<N, N>> lu(m);

    if (!lu.isInvertible()) {
        return std::nullopt;
    }

    return lu.inverse();
}

}
