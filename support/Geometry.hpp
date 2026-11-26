#pragma once

inline constexpr double Pi = 3.14159265358979323846;
inline constexpr double Tolerance = 1e-6;

struct Vec3 {
    double x = 0, y = 0, z = 0;
    static double Dot(const Vec3& a, const Vec3& b);
    double Norm() const;
};

bool isFinite(const Vec3& v);
