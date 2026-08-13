#pragma once

#include <Eigen/Dense>

namespace gnc::math {

template <int N>
using Vector = Eigen::Matrix<double, N, 1>;

template <int Rows, int Cols>
using Matrix = Eigen::Matrix<double, Rows, Cols>;

}
