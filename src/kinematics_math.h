#ifndef KINEMATICS_MATH_H
#define KINEMATICS_MATH_H

#include <stddef.h>
#include <stdint.h>
#include <kinematics_delta_3dof_linear.h>
#include <math.h>

// Chọn hàm toán học và hằng số theo kiểu số thực (float/double)
// Cho phép override qua macro (-DKINEMATICS_SIN=...) để dùng hàm tối ưu trên MCU (CMSIS-DSP, CORDIC...)
#define KF(x) ((Kinematics_Float_t)(x))

#if defined(KINEMATICS_USE_DOUBLE)
#define KINEMATICS_EPS_SCALE KF(1e-12)
#ifndef KINEMATICS_SQRT
#define KINEMATICS_SQRT(x) sqrt(x)
#endif
#ifndef KINEMATICS_SIN
#define KINEMATICS_SIN(x) sin(x)
#endif
#ifndef KINEMATICS_COS
#define KINEMATICS_COS(x) cos(x)
#endif
#ifndef KINEMATICS_ATAN2
#define KINEMATICS_ATAN2(y, x) atan2(y, x)
#endif
#ifndef KINEMATICS_FABS
#define KINEMATICS_FABS(x) fabs(x)
#endif
#else
#define KINEMATICS_EPS_SCALE KF(1e-6)
#ifndef KINEMATICS_SQRT
#define KINEMATICS_SQRT(x) sqrtf(x)
#endif
#ifndef KINEMATICS_SIN
#define KINEMATICS_SIN(x) sinf(x)
#endif
#ifndef KINEMATICS_COS
#define KINEMATICS_COS(x) cosf(x)
#endif
#ifndef KINEMATICS_ATAN2
#define KINEMATICS_ATAN2(y, x) atan2f(y, x)
#endif
#ifndef KINEMATICS_FABS
#define KINEMATICS_FABS(x) fabsf(x)
#endif
#endif

#define KINEMATICS_RAD2DEG KF(57.29577951308232087680) // 180 / pi
#define KINEMATICS_DEG2RAD KF(0.01745329251994329577) // pi / 180

static const Kinematics_Float_t KINEMATICS_COS120 = KF(-0.5);                   // cos(+-120)
static const Kinematics_Float_t KINEMATICS_SIN120 = KF(0.86602540378443864676); // sin(120) = sqrt(3)/2
static const Kinematics_Float_t KINEMATICS_SQRT3 = KF(1.73205080756887729353);  // sqrt(3)

static inline Kinematics_Float_t sqr(Kinematics_Float_t x)
{
    return x * x;
}

static inline Kinematics_Float_t rad2deg(Kinematics_Float_t r)
{
    return r * KINEMATICS_RAD2DEG;
}

static inline Kinematics_Float_t deg2rad(Kinematics_Float_t r)
{
    return r * KINEMATICS_DEG2RAD;
}

static inline void Passive_Rotation_120(const Kinematics_Float_t * const xOld,
                                        const Kinematics_Float_t * const yOld,
                                        const Kinematics_Float_t * const zOld,
                                        const int8_t * const phi,
                                        Kinematics_Float_t * const xNew,
                                        Kinematics_Float_t * const yNew,
                                        Kinematics_Float_t * const zNew)
{
    // Check ERR
    if (xOld == NULL || yOld == NULL || zOld == NULL || xNew == NULL || yNew == NULL || zNew == NULL || phi == NULL) {
        return;
    }

    // phi: 0, 120, -120
    if (*phi == 0)
    {
        // Giữ nguyên tọa độ x khi góc quay bằng 0
        *xNew = *xOld;
        // Giữ nguyên tọa độ y khi góc quay bằng 0
        *yNew = *yOld;
        // Giữ nguyên tọa độ z khi góc quay bằng 0
        *zNew = *zOld;
        // Thoát sớm vì không cần xoay
        return;
    }

    // Chọn dấu sin(120°) theo chiều góc phi
    const Kinematics_Float_t s = (*phi > 0) ? KINEMATICS_SIN120 : -KINEMATICS_SIN120;

    // Tính tọa độ x mới sau phép quay thụ động quanh trục Z
    *xNew = (*xOld) * KINEMATICS_COS120 + (*yOld) * s;
    // Tính tọa độ y mới sau phép quay thụ động quanh trục Z
    *yNew = -(*xOld) * s + (*yOld) * KINEMATICS_COS120;
    // Giữ nguyên tọa độ z sau phép quay quanh trục Z
    *zNew = *zOld;
}

#endif /* KINEMATICS_MATH_H */
