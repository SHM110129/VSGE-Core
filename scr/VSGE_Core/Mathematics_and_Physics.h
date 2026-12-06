#ifndef MATHEMATICS_AND_PHYSICS_H
#define MATHEMATICS_AND_PHYSICS_H
#pragma warning(push)
#pragma warning(disable: 4505)
#include "BasicHeaders.h"
namespace Mathematics_and_Physics {
	template<typename T> struct Point3 {
		T x, y, z;
		Point3() : x{ T(0) }, y{ T(0) }, z{ T(0) } {}
		Point3(const T nx, const T ny, const T nz) : x{ nx }, y{ ny }, z{ nz } {}
	};
	template<typename T> struct Vector3 {
		T x, y, z;
		Vector3() : x{ T(0) }, y{ T(0) }, z{ T(0) } {}
		Vector3(const T nx, const T ny, const T nz) : x{ nx }, y{ ny }, z{ nz } {}
	};
	template<typename T> struct Vector4 {
		T x, y, z, w;
		Vector4() : x{ T(0) }, y{ T(0) }, z{ T(0) }, w{ T(0) } {}
		Vector4(const T nx, const T ny, const T nz, const T nw) : x{ nx }, y{ ny }, z{ nz }, w{ nw } {}
	};
    template<typename T> struct Matrix44 {
        T v[16];
        Matrix44() : v{} {}
    };
    template<typename T, size_t Alignment = 32> struct AlignedAllocator {
        using value_type = T;
        using pointer = T*;
        using const_pointer = const T*;
        using size_type = size_t;
        using difference_type = ptrdiff_t;
        template<typename U> struct rebind { using other = AlignedAllocator<U, Alignment>; };
        AlignedAllocator() = default;
        template<typename U> AlignedAllocator(const AlignedAllocator<U, Alignment>&) {}
        T* allocate(const size_t n) {
#if defined(_MSC_VER)
            void* p = _aligned_malloc(n * sizeof(T), Alignment);
#else
            void* p = nullptr;
            if (posix_memalign(&p, Alignment, n * sizeof(T)) != 0) p = nullptr;
#endif
            if (!p) throw std::bad_alloc();
            return static_cast<T*>(p);
        }
        void deallocate(T* p, size_t) {
#if defined(_MSC_VER)
            _aligned_free(p);
#else
            free(p);
#endif
        }
        template<typename U> bool operator==(const AlignedAllocator<U, Alignment>&) const { return true; }
        template<typename U> bool operator!=(const AlignedAllocator<U, Alignment>&) const { return false; }
    };
    template<typename T> using AlignedVector = std::vector<T, AlignedAllocator<T>>;
    template<typename T> static constexpr T Pi() { return T(3.14159265358979323846264338327950288L); }
    template<typename T> static Point3<T> ToPoint(const Vector3<T>& vec) { return Point3<T>(vec.x, vec.y, vec.z); }
    template<typename T> static Vector3<T> ToVector(const Point3<T>& poi) { return Vector3<T>(poi.x, poi.y, poi.z); }
    template<typename T> static Vector3<T> Add(const Vector3<T>& a, const Vector3<T>& b) { return Vector3<T>(a.x + b.x, a.y + b.y, a.z + b.z); }
    template<typename T> static Vector3<T> Sub(const Vector3<T>& a, const Vector3<T>& b) { return Vector3<T>(a.x - b.x, a.y - b.y, a.z - b.z); }
    template<typename T> static Point3<T> Add(const Vector3<T>& v, const Point3<T>& p) { return Point3<T>(v.x + p.x, v.y + p.y, v.z + p.z); }
    template<typename T> static Point3<T> Add(const Point3<T>& p, const Vector3<T>& v) { return Add(v, p); }
    template<typename T> static Vector3<T> Sub(const Point3<T>& a, const Point3<T>& b) { return Vector3<T>(a.x - b.x, a.y - b.y, a.z - b.z); }
    template<typename T> static Vector3<T> Mul(const Vector3<T>& v, const T s) { return Vector3<T>(v.x * s, v.y * s, v.z * s); }
    template<typename T> static Vector3<T> Mul(const T s, const Vector3<T>& v) { return Mul(v, s); }
    template<typename T> static Vector3<T> ToVec(const Point3<T>& p) { return Vector3<T>(p.x, p.y, p.z); }
    template<typename T> static T Dot(const Vector3<T>& a, const Vector3<T>& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    template<typename T> static Vector3<T> Cross(const Vector3<T>& a, const Vector3<T>& b) { return Vector3<T>(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
    template<typename T> static T LenSq(const Vector3<T>& v) { return Dot(v, v); }
    template<typename T> static T Len(const Vector3<T>& v) { return std::sqrt(LenSq(v)); }
    template<typename T> static Vector3<T> Normalize(const Vector3<T>& v) {
        const T l = Len(v);
        const T eps = T(64) * (std::numeric_limits<T>::epsilon)() * std::max(l, T(1));
        if (l <= eps) return v;
        return Mul(v, T(1) / l);
    }
    template<typename T> static T Min3(const T a, const T b, const T c) { return std::min(a, std::min(b, c)); }
    template<typename T> static T Max3(const T a, const T b, const T c) { return std::max(a, std::max(b, c)); }
    template<typename T> static T Clamp(const T v, const T lo, const T hi) { return std::min(std::max(v, lo), hi); }
    template<typename T> static void MakeIdentity(Matrix44<T>& m) {
        for (int i = 0; i < 16; ++i) m.v[i] = T(0);
        m.v[0] = m.v[5] = m.v[10] = m.v[15] = T(1);
    }
    template<typename T> static Matrix44<T> Mul(const Matrix44<T>& a, const Matrix44<T>& b) {
        Matrix44<T> r;
        for (int c = 0; c < 4; ++c)
            for (int row = 0; row < 4; ++row)
                r.v[c * 4 + row] = a.v[row] * b.v[c * 4 + 0] + a.v[4 + row] * b.v[c * 4 + 1]
                + a.v[8 + row] * b.v[c * 4 + 2] + a.v[12 + row] * b.v[c * 4 + 3];
        return r;
    }
    template<typename T> static Vector4<T> Mul(const Matrix44<T>& m, const Vector4<T>& p) {
        return Vector4<T>(
            m.v[0] * p.x + m.v[4] * p.y + m.v[8] * p.z + m.v[12] * p.w,
            m.v[1] * p.x + m.v[5] * p.y + m.v[9] * p.z + m.v[13] * p.w,
            m.v[2] * p.x + m.v[6] * p.y + m.v[10] * p.z + m.v[14] * p.w,
            m.v[3] * p.x + m.v[7] * p.y + m.v[11] * p.z + m.v[15] * p.w);
    }
    template<typename T> static Vector4<T> Mul(const Matrix44<T>& m, const Point3<T>& p) {
        return Vector4<T>(
            m.v[0] * p.x + m.v[4] * p.y + m.v[8] * p.z + m.v[12],
            m.v[1] * p.x + m.v[5] * p.y + m.v[9] * p.z + m.v[13],
            m.v[2] * p.x + m.v[6] * p.y + m.v[10] * p.z + m.v[14],
            m.v[3] * p.x + m.v[7] * p.y + m.v[11] * p.z + m.v[15]);
    }
    static_assert(sizeof(Point3<double>) == 24);
    static_assert(sizeof(Vector3<float>) == 12);
    static_assert(sizeof(Matrix44<double>) == 128);
    static bool SelfCheckMath() {
        bool ok = true;
        const Vector3<double> ex(1, 0, 0), ey(0, 1, 0);
        ok = ok && (Dot(ex, ex) == 1.0) && (Dot(ex, ey) == 0.0);
        const Vector3<double> cz = Cross(ex, ey);
        ok = ok && (cz.x == 0) && (cz.y == 0) && (cz.z == 1);
        Matrix44<double> id, r;
        MakeIdentity(id);
        r = Mul(id, id);
        for (int i = 0; i < 16; ++i) ok = ok && (r.v[i] == id.v[i]);
        const Vector3<double> n = Normalize(Vector3<double>(3, 4, 0));
        ok = ok && (std::fabs(Len(n) - 1.0) < 1e-15);
        ok = ok && (std::fabs(n.x - 0.6) < 1e-15) && (std::fabs(n.y - 0.8) < 1e-15);
        return ok;
    }
}
#pragma warning(pop)
#endif
