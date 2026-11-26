#pragma once
#include "Quat.hpp"

struct Vec4 {
    double x = 0, y = 0, z = 0, w = 0;
};

struct Matrix4x4 {
    double m[16] = {};

    static Matrix4x4 Identity();
    double& At(std::size_t row, std::size_t col) { return m[row * 4 + col]; }
    double At(std::size_t row, std::size_t col) const { return m[row * 4 + col]; }
    Matrix4x4 Multiply(const Matrix4x4& other) const;
    Vec4 Multiply(const Vec4& v) const;

    bool IsAffine() const;
    Vec3 TransformPoint(const Vec3& p) const;
    Vec3 TransformVector(const Vec3& v) const;
    static Matrix4x4 Translate(const Vec3& t);
    static Matrix4x4 Scale(const Vec3& s);
    static Matrix4x4 Rotate(const Matrix3x3& R);
    static Matrix4x4 Rotate(const Quat& q);
    static Matrix4x4 FromTRS(const Vec3& t, const Matrix3x3& R, const Vec3& s);
    static Matrix4x4 FromTRS(const Vec3& t, const Quat& q, const Vec3& s);

    Matrix4x4 InverseTR() const;
    Matrix4x4 InverseTRS() const;

    Vec3 GetTranslation() const;
    Matrix3x3 GetRotation() const;
    Quat GetRotationQuat() const;
    Vec3 GetScale() const;
    Matrix3x3 GetRotationScale() const;
    void SetTranslation(const Vec3& t);
    void SetRotation(const Matrix3x3& R);
    void SetRotation(const Quat& q);
    void SetScale(const Vec3& s);
    void SetRotationScale(const Matrix3x3& RS);
    void SetTRS(const Vec3& t, const Matrix3x3& R, const Vec3& s);
    void SetTRS(const Vec3& t, const Quat& q, const Vec3& s);
};
