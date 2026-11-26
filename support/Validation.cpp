#include "Validation.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <type_traits>

namespace {

constexpr double ResultTolerance = 5e-6;

Matrix3x3 rotationInput(const Input& input) {
    const auto toRadians = [](double degrees) { return std::remainder(degrees, 360.0) * (Pi / 180); };
    return Matrix3x3::FromEulerZYX(toRadians(input.euler.x), toRadians(input.euler.y), toRadians(input.euler.z));
}

Matrix4x4 translationMatrix(const Vec3& t) {
    return {{1, 0, 0, t.x, 0, 1, 0, t.y, 0, 0, 1, t.z, 0, 0, 0, 1}};
}

Matrix4x4 scaleMatrix(const Vec3& s) {
    return {{s.x, 0, 0, 0, 0, s.y, 0, 0, 0, 0, s.z, 0, 0, 0, 0, 1}};
}

Matrix4x4 rotationMatrix(const Matrix3x3& r) {
    return {{r.m[0], r.m[1], r.m[2], 0, r.m[3], r.m[4], r.m[5], 0,
             r.m[6], r.m[7], r.m[8], 0, 0, 0, 0, 1}};
}

Matrix4x4 referenceRotation(Task task, const Input& in) {
    return rotationMatrix(usesQuaternion(task) ? in.quaternion.ToMatrix3x3() : rotationInput(in));
}

bool affine(const Matrix4x4& a) {
    return std::all_of(std::begin(a.m), std::end(a.m), [](double x) { return std::isfinite(x); })
        && std::abs(a.m[12]) <= Tolerance && std::abs(a.m[13]) <= Tolerance
        && std::abs(a.m[14]) <= Tolerance && std::abs(a.m[15] - 1) <= Tolerance;
}

void requireAffine(const Matrix4x4& a) {
    if (!affine(a)) throw std::invalid_argument("La matriu no és afí");
}

Matrix3x3 linearBlock(const Matrix4x4& a) {
    return {{a.m[0], a.m[1], a.m[2], a.m[4], a.m[5], a.m[6], a.m[8], a.m[9], a.m[10]}};
}

Vec3 scaleOf(const Matrix3x3& linear) {
    Vec3 s{Vec3{linear.m[0], linear.m[3], linear.m[6]}.Norm(),
           Vec3{linear.m[1], linear.m[4], linear.m[7]}.Norm(),
           Vec3{linear.m[2], linear.m[5], linear.m[8]}.Norm()};
    if (!isFinite(s)) throw std::overflow_error("L'escala no és finita");
    if (s.x != 0 && s.y != 0 && s.z != 0) {
        const Matrix3x3 directions{{linear.m[0]/s.x, linear.m[1]/s.y, linear.m[2]/s.z,
                                   linear.m[3]/s.x, linear.m[4]/s.y, linear.m[5]/s.z,
                                   linear.m[6]/s.x, linear.m[7]/s.y, linear.m[8]/s.z}};
        if (directions.Det() < 0) s.x = -s.x;
    }
    return s;
}

Matrix3x3 rotationOf(Matrix3x3 linear) {
    const auto s = scaleOf(linear);
    if (s.x == 0 || s.y == 0 || s.z == 0)
        throw std::invalid_argument("L'escala és singular");
    for (std::size_t i = 0; i < 9; i += 3) {
        linear.m[i] /= s.x;
        linear.m[i + 1] /= s.y;
        linear.m[i + 2] /= s.z;
    }
    if (!linear.IsRotation()) throw std::invalid_argument("La matriu no és TRS");
    return linear;
}

Matrix4x4 withBlock(Matrix4x4 a, const Matrix3x3& block) {
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
            a.At(i, j) = block.At(i, j);
    return a;
}

Result reference(Task task, const Input& in) {
    const auto& a = in.matrix;
    const auto linear = linearBlock(a);
    const Vec3 t{a.m[3], a.m[7], a.m[11]};
    switch (task) {
    case Task::IsAffine: return affine(a);
    case Task::TransformPoint: {
        const Vec4 p = a.Multiply(Vec4{in.point.x, in.point.y, in.point.z, 1});
        if (!std::isfinite(p.w) || std::abs(p.w) <= Tolerance)
            throw std::invalid_argument("El punt transformat té w nul o no finit");
        return Vec3{p.x / p.w, p.y / p.w, p.z / p.w};
    }
    case Task::TransformVector: return linear.Multiply(in.vector);
    case Task::Translate: return translationMatrix(in.translation);
    case Task::Scale: return scaleMatrix(in.scale);
    case Task::RotateMatrix:
    case Task::RotateQuat: return referenceRotation(task, in);
    case Task::FromTRSMatrix:
    case Task::FromTRSQuat:
    case Task::SetTRSMatrix:
    case Task::SetTRSQuat:
        return translationMatrix(in.translation).Multiply(referenceRotation(task, in))
            .Multiply(scaleMatrix(in.scale));
    case Task::InverseTR:
        requireAffine(a);
        if (!linear.IsRotation()) throw std::invalid_argument("La matriu no és TR");
        return Matrix4x4::Identity();
    case Task::InverseTRS:
        requireAffine(a);
        rotationOf(linear);
        return Matrix4x4::Identity();
    case Task::GetTranslation: requireAffine(a); return t;
    case Task::GetRotation: requireAffine(a); return rotationOf(linear);
    case Task::GetRotationQuat: requireAffine(a); return Quat::FromMatrix3x3(rotationOf(linear));
    case Task::GetScale: requireAffine(a); return scaleOf(linear);
    case Task::GetRotationScale: requireAffine(a); return linear;
    case Task::SetTranslation: {
        Matrix4x4 result = a;
        result.m[3] = in.translation.x;
        result.m[7] = in.translation.y;
        result.m[11] = in.translation.z;
        return result;
    }
    case Task::SetRotationMatrix:
    case Task::SetRotationQuat:
        requireAffine(a);
        return withBlock(a, linearBlock(referenceRotation(task, in).Multiply(scaleMatrix(scaleOf(linear)))));
    case Task::SetScale:
        requireAffine(a);
        return withBlock(a, linearBlock(rotationMatrix(rotationOf(linear)).Multiply(scaleMatrix(in.scale))));
    case Task::SetRotationScale: return withBlock(a, in.rotationScale);
    case Task::Count: break;
    }
    throw std::logic_error("Operació desconeguda");
}

Result execute(Task task, const Input& in) {
    Matrix4x4 a = in.matrix;
    switch (task) {
    case Task::IsAffine: return a.IsAffine();
    case Task::TransformPoint: return a.TransformPoint(in.point);
    case Task::TransformVector: return a.TransformVector(in.vector);
    case Task::Translate: return Matrix4x4::Translate(in.translation);
    case Task::Scale: return Matrix4x4::Scale(in.scale);
    case Task::RotateMatrix: return Matrix4x4::Rotate(rotationInput(in));
    case Task::RotateQuat: return Matrix4x4::Rotate(in.quaternion);
    case Task::FromTRSMatrix: return Matrix4x4::FromTRS(in.translation, rotationInput(in), in.scale);
    case Task::FromTRSQuat: return Matrix4x4::FromTRS(in.translation, in.quaternion, in.scale);
    case Task::InverseTR: return a.InverseTR();
    case Task::InverseTRS: return a.InverseTRS();
    case Task::GetTranslation: return a.GetTranslation();
    case Task::GetRotation: return a.GetRotation();
    case Task::GetRotationQuat: return a.GetRotationQuat();
    case Task::GetScale: return a.GetScale();
    case Task::GetRotationScale: return a.GetRotationScale();
    case Task::SetTranslation: a.SetTranslation(in.translation); return a;
    case Task::SetRotationMatrix: a.SetRotation(rotationInput(in)); return a;
    case Task::SetRotationQuat: a.SetRotation(in.quaternion); return a;
    case Task::SetScale: a.SetScale(in.scale); return a;
    case Task::SetRotationScale: a.SetRotationScale(in.rotationScale); return a;
    case Task::SetTRSMatrix: a.SetTRS(in.translation, rotationInput(in), in.scale); return a;
    case Task::SetTRSQuat: a.SetTRS(in.translation, in.quaternion, in.scale); return a;
    case Task::Count: break;
    }
    throw std::logic_error("Operació desconeguda");
}

bool close(double actual, double expected) {
    return std::isfinite(actual) && std::isfinite(expected)
        && std::abs(actual - expected) <= ResultTolerance * std::max(1.0, std::abs(expected));
}

template <std::size_t N>
bool close(const double (&actual)[N], const double (&expected)[N]) {
    for (std::size_t i = 0; i < N; ++i)
        if (!close(actual[i], expected[i])) return false;
    return true;
}

bool matches(const Result& result, const Result& reference) {
    return std::visit([&](const auto& actual) {
        using T = std::decay_t<decltype(actual)>;
        const auto& expected = std::get<T>(reference);
        if constexpr (std::is_same_v<T, bool>) return actual == expected;
        else if constexpr (std::is_same_v<T, Vec3>)
            return close(actual.x, expected.x) && close(actual.y, expected.y) && close(actual.z, expected.z);
        else if constexpr (std::is_same_v<T, Matrix3x3> || std::is_same_v<T, Matrix4x4>)
            return close(actual.m, expected.m);
        else if constexpr (std::is_same_v<T, Quat>) {
            const double direct[] = {actual.s, actual.x, actual.y, actual.z};
            const double opposite[] = {-actual.s, -actual.x, -actual.y, -actual.z};
            const double target[] = {expected.s, expected.x, expected.y, expected.z};
            return close(direct, target) || close(opposite, target);
        } else return false;
    }, result);
}

}

Input exampleInput(int index) {
    Input in;
    const double halfAngleComponent = std::sqrt(0.5);
    in.quaternion = {halfAngleComponent, 0, 0, halfAngleComponent};
    if (index == 0) return in;
    if (index == 1) in.scale = {1, 1, 1};
    if (index == 3) in.scale.x = -in.scale.x;
    if (index == 4) in.scale.y = 0;
    const bool compoundRotation = index == 2 || index == 3;
    if (compoundRotation) in.euler = {35, -20, 15};
    const Matrix3x3 rotation = rotationInput(in);
    if (compoundRotation) in.quaternion = Quat::FromMatrix3x3(rotation);
    in.matrix = translationMatrix(in.translation).Multiply(rotationMatrix(rotation))
        .Multiply(scaleMatrix(in.scale));
    in.rotationScale = linearBlock(in.matrix);
    if (index == 5) in.matrix.At(3, 0) = 0.25;
    return in;
}

Report runTask(Task task, const Input& input) {
    Result expected;
    std::string invalid;
    try {
        expected = reference(task, input);
    } catch (const std::exception& error) {
        invalid = error.what();
    }

    Result actual;
    try {
        actual = execute(task, input);
    } catch (const std::invalid_argument& error) {
        return {{}, !invalid.empty(), error.what()};
    } catch (const std::logic_error& error) {
        return {{}, false, error.what()};
    } catch (const std::runtime_error& error) {
        return {{}, !invalid.empty(), error.what()};
    }
    if (!invalid.empty()) return {actual, false, "Entrada invàlida. " + invalid};

    bool correct;
    if (task == Task::InverseTR || task == Task::InverseTRS) {
        const auto& inverse = std::get<Matrix4x4>(actual);
        const auto identity = Matrix4x4::Identity();
        correct = close(input.matrix.Multiply(inverse).m, identity.m)
            && close(inverse.Multiply(input.matrix).m, identity.m);
    } else {
        correct = matches(actual, expected);
    }
    return {actual, correct, correct ? "" : "El resultat difereix del valor de referència."};
}
