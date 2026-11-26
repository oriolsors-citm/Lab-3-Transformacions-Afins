#include "Matrix4x4.hpp"
#include <stdexcept>

Matrix4x4 Matrix4x4::Identity() {
    return {{1, 0, 0, 0,
             0, 1, 0, 0,
             0, 0, 1, 0,
             0, 0, 0, 1}};
}

Matrix4x4 Matrix4x4::Multiply(const Matrix4x4& other) const {
    Matrix4x4 product;
    for (std::size_t i = 0; i < 4; ++i)
        for (std::size_t j = 0; j < 4; ++j)
            for (std::size_t k = 0; k < 4; ++k)
                product.At(i, j) += At(i, k) * other.At(k, j);
    return product;
}

Vec4 Matrix4x4::Multiply(const Vec4& v) const {
    return {m[0] * v.x + m[1] * v.y + m[2] * v.z + m[3] * v.w,
            m[4] * v.x + m[5] * v.y + m[6] * v.z + m[7] * v.w,
            m[8] * v.x + m[9] * v.y + m[10] * v.z + m[11] * v.w,
            m[12] * v.x + m[13] * v.y + m[14] * v.z + m[15] * v.w};
}

bool Matrix4x4::IsAffine() const {
    // TODO: IsAffine
    throw std::logic_error("IsAffine pendent");
}

Vec3 Matrix4x4::TransformPoint(const Vec3&) const {
    // TODO: TransformPoint
    throw std::logic_error("TransformPoint pendent");
}

Vec3 Matrix4x4::TransformVector(const Vec3&) const {
    // TODO: TransformVector
    throw std::logic_error("TransformVector pendent");
}

Matrix4x4 Matrix4x4::Translate(const Vec3&) {
    // TODO: Translate
    throw std::logic_error("Translate pendent");
}

Matrix4x4 Matrix4x4::Scale(const Vec3&) {
    // TODO: Scale
    throw std::logic_error("Scale pendent");
}

Matrix4x4 Matrix4x4::Rotate(const Matrix3x3&) {
    // TODO: Rotate
    throw std::logic_error("Rotate pendent");
}

Matrix4x4 Matrix4x4::Rotate(const Quat&) {
    // TODO: Rotate
    throw std::logic_error("Rotate pendent");
}

Matrix4x4 Matrix4x4::FromTRS(const Vec3&, const Matrix3x3&, const Vec3&) {
    // TODO: FromTRS
    throw std::logic_error("FromTRS pendent");
}

Matrix4x4 Matrix4x4::FromTRS(const Vec3&, const Quat&, const Vec3&) {
    // TODO: FromTRS
    throw std::logic_error("FromTRS pendent");
}

Matrix4x4 Matrix4x4::InverseTR() const {
    // TODO: InverseTR
    throw std::logic_error("InverseTR pendent");
}

Matrix4x4 Matrix4x4::InverseTRS() const {
    // TODO: InverseTRS
    throw std::logic_error("InverseTRS pendent");
}

Vec3 Matrix4x4::GetTranslation() const {
    // TODO: GetTranslation
    throw std::logic_error("GetTranslation pendent");
}

Matrix3x3 Matrix4x4::GetRotation() const {
    // TODO: GetRotation
    throw std::logic_error("GetRotation pendent");
}

Quat Matrix4x4::GetRotationQuat() const {
    // TODO: GetRotationQuat
    throw std::logic_error("GetRotationQuat pendent");
}

Vec3 Matrix4x4::GetScale() const {
    // TODO: GetScale
    throw std::logic_error("GetScale pendent");
}

Matrix3x3 Matrix4x4::GetRotationScale() const {
    // TODO: GetRotationScale
    throw std::logic_error("GetRotationScale pendent");
}

void Matrix4x4::SetTranslation(const Vec3&) {
    // TODO: SetTranslation
    throw std::logic_error("SetTranslation pendent");
}

void Matrix4x4::SetRotation(const Matrix3x3&) {
    // TODO: SetRotation
    throw std::logic_error("SetRotation pendent");
}

void Matrix4x4::SetRotation(const Quat&) {
    // TODO: SetRotation
    throw std::logic_error("SetRotation pendent");
}

void Matrix4x4::SetScale(const Vec3&) {
    // TODO: SetScale
    throw std::logic_error("SetScale pendent");
}

void Matrix4x4::SetRotationScale(const Matrix3x3&) {
    // TODO: SetRotationScale
    throw std::logic_error("SetRotationScale pendent");
}

void Matrix4x4::SetTRS(const Vec3&, const Matrix3x3&, const Vec3&) {
    // TODO: SetTRS
    throw std::logic_error("SetTRS pendent");
}

void Matrix4x4::SetTRS(const Vec3&, const Quat&, const Vec3&) {
    // TODO: SetTRS
    throw std::logic_error("SetTRS pendent");
}
