#pragma once
#include "Matrix3x3.hpp"

struct Quat {
    double s = 1, x = 0, y = 0, z = 0;
    Quat Normalized() const;
    static Quat FromMatrix3x3(const Matrix3x3& matrix);
    Matrix3x3 ToMatrix3x3() const;
};
