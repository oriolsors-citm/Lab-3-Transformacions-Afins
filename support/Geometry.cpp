#include "Geometry.hpp"
#include "Matrix3x3.hpp"
#include "Quat.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

bool isFinite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
double Vec3::Dot(const Vec3& a, const Vec3& b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double Vec3::Norm() const { return std::hypot(x,y,z); }
Quat Quat::Normalized() const {
    if (!std::isfinite(s) || !isFinite({x,y,z}))
        throw std::invalid_argument("Quaternió no finit");
    const double scale = std::max({std::abs(s),std::abs(x),std::abs(y),std::abs(z)});
    if (scale == 0) throw std::invalid_argument("No es pot normalitzar el quaternió nul");
    Quat q{s/scale,x/scale,y/scale,z/scale};
    const double n = std::sqrt(q.s*q.s+q.x*q.x+q.y*q.y+q.z*q.z);
    return {q.s/n,q.x/n,q.y/n,q.z/n};
}
double& Matrix3x3::At(std::size_t row, std::size_t col) {
    if (row >= 3 || col >= 3) throw std::out_of_range("Índex de matriu fora de rang");
    return m[row*3+col];
}
double Matrix3x3::At(std::size_t row, std::size_t col) const {
    if (row >= 3 || col >= 3) throw std::out_of_range("Índex de matriu fora de rang");
    return m[row*3+col];
}
Matrix3x3 Matrix3x3::Identity() { return {{1,0,0,0,1,0,0,0,1}}; }
Vec3 Matrix3x3::Multiply(const Vec3& v) const {
    return {m[0]*v.x+m[1]*v.y+m[2]*v.z,
            m[3]*v.x+m[4]*v.y+m[5]*v.z,
            m[6]*v.x+m[7]*v.y+m[8]*v.z};
}
Matrix3x3 Matrix3x3::Multiply(const Matrix3x3& b) const {
    Matrix3x3 c;
    for (std::size_t i=0;i<3;++i)
        for (std::size_t j=0;j<3;++j)
            for (std::size_t k=0;k<3;++k) c.At(i,j)+=At(i,k)*b.At(k,j);
    return c;
}
double Matrix3x3::Det() const {
    return m[0]*(m[4]*m[8]-m[5]*m[7])-m[1]*(m[3]*m[8]-m[5]*m[6])
        +m[2]*(m[3]*m[7]-m[4]*m[6]);
}
Matrix3x3 Matrix3x3::Transposed() const {
    return {{m[0],m[3],m[6],m[1],m[4],m[7],m[2],m[5],m[8]}};
}
double Matrix3x3::Trace() const { return m[0]+m[4]+m[8]; }

bool Matrix3x3::IsRotation() const {
    for (double value : m) if (!std::isfinite(value)) return false;
    const Matrix3x3 gram = Transposed().Multiply(*this);
    for (std::size_t i=0;i<3;++i)
        for (std::size_t j=0;j<3;++j)
            if (std::abs(gram.At(i,j)-(i==j ? 1.0 : 0.0)) > Tolerance) return false;
    return std::abs(Det()-1.0) <= Tolerance;
}

Matrix3x3 Matrix3x3::FromEulerZYX(double yaw, double pitch, double roll) {
    if (!std::isfinite(yaw) || !std::isfinite(pitch) || !std::isfinite(roll))
        throw std::invalid_argument("Angles no finits");
    const auto cosSin = [](double angle) -> std::pair<double, double> {
        if (std::abs(angle) == Pi / 2) return {0, std::copysign(1.0, angle)};
        if (std::abs(angle) == Pi) return {-1, 0};
        return {std::cos(angle), std::sin(angle)};
    };
    const auto [cy, sy] = cosSin(yaw);
    const auto [cp, sp] = cosSin(pitch);
    const auto [cr, sr] = cosSin(roll);
    return {{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr,
             sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr,-sp,cp*sr,cp*cr}};
}

Matrix3x3 Quat::ToMatrix3x3() const {
    const Quat q = Normalized();
    const double ss = q.s*q.s, xx = q.x*q.x, yy = q.y*q.y, zz = q.z*q.z;
    const double xy = q.x*q.y, xz = q.x*q.z, yz = q.y*q.z;
    const double sx = q.s*q.x, sy = q.s*q.y, sz = q.s*q.z;
    const double normSquared = ss + xx + yy + zz;
    return {{((ss+xx)-(yy+zz))/normSquared, 2*(xy-sz)/normSquared, 2*(xz+sy)/normSquared,
             2*(xy+sz)/normSquared, ((ss+yy)-(xx+zz))/normSquared, 2*(yz-sx)/normSquared,
             2*(xz-sy)/normSquared, 2*(yz+sx)/normSquared, ((ss+zz)-(xx+yy))/normSquared}};
}

Quat Quat::FromMatrix3x3(const Matrix3x3& r) {
    if (!r.IsRotation()) throw std::invalid_argument("La matriu no és una rotació");
    Quat q;
    if (r.Trace()>0) {
        const double t=2*std::sqrt(std::max(0.0,1+r.Trace()));
        q={t/4,(r.m[7]-r.m[5])/t,(r.m[2]-r.m[6])/t,(r.m[3]-r.m[1])/t};
    } else {
        int k=0;
        if (r.m[4]>r.m[0]) k=1;
        if (r.m[8]>r.At(k,k)) k=2;
        const int j=(k+1)%3, l=(k+2)%3;
        const double t=2*std::sqrt(std::max(0.0,1+r.At(k,k)-r.At(j,j)-r.At(l,l)));
        double v[3]={};
        v[k]=t/4; v[j]=(r.At(k,j)+r.At(j,k))/t; v[l]=(r.At(k,l)+r.At(l,k))/t;
        q={(r.At(l,j)-r.At(j,l))/t,v[0],v[1],v[2]};
    }
    return q.Normalized();
}
