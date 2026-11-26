#pragma once
#include "Matrix4x4.hpp"
#include <string>
#include <variant>

enum class Task {
    IsAffine, TransformPoint, TransformVector, Translate, Scale,
    RotateMatrix, RotateQuat, FromTRSMatrix, FromTRSQuat,
    InverseTR, InverseTRS, GetTranslation, GetRotation, GetRotationQuat,
    GetScale, GetRotationScale, SetTranslation, SetRotationMatrix,
    SetRotationQuat, SetScale, SetRotationScale, SetTRSMatrix, SetTRSQuat, Count
};

inline constexpr bool usesQuaternion(Task task) {
    return task == Task::RotateQuat || task == Task::FromTRSQuat
        || task == Task::SetRotationQuat || task == Task::SetTRSQuat;
}

struct Input {
    Matrix4x4 matrix = Matrix4x4::Identity();
    Vec3 translation{3, 1, 0};
    Vec3 scale{2, 3, 4};
    Vec3 point{1, 2, 3};
    Vec3 vector{1, 2, 3};
    Vec3 euler{90, 0, 0};
    Quat quaternion;
    Matrix3x3 rotationScale = Matrix3x3::Identity();
};

using Result = std::variant<std::monostate, bool, Vec3, Matrix3x3, Quat, Matrix4x4>;

struct Report {
    Result result;
    bool correct = false;
    std::string detail;
};

Input exampleInput(int index);
Report runTask(Task task, const Input& input);
