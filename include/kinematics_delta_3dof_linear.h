#ifndef KINEMATICS_DELTA_3DOF_LINEAR_H
#define KINEMATICS_DELTA_3DOF_LINEAR_H

#include <stdint.h>

#if defined(KINEMATICS_USE_DOUBLE)
    typedef double Kinematics_Float_t;
#else
    typedef float Kinematics_Float_t;
#endif

// Số trục dẫn động của robot Delta 3DOF Linear
#define DELTA3DOF_AXIS_COUNT 3U

// Mã trạng thái trả về của các API động học Delta 3DOF Linear
typedef enum {
    KINEMATICS_ERROR_NONE = 0,          /**< Thực thi thành công, không có lỗi. */
    KINEMATICS_ERROR_INVALID_ARGUMENTS, /**< Con trỏ NULL, giá trị NaN/Inf, hoặc tham số hình học/góc ngoài miền hợp lệ. */
    KINEMATICS_ERROR_INVALID_PARAM,
    KINEMATICS_ERROR_OUT_OF_WORKSPACE,  /**< Điểm mục tiêu hoặc nghiệm nằm ngoài vùng làm việc (bao gồm `z >= 0`). */
    KINEMATICS_ERROR_DIVIDE_BY_ZERO,    /**< Cấu hình suy biến dẫn đến mẫu số bằng 0 khi giải phương trình. */
    KINEMATICS_ERROR_UNKNOWN            /**< Lỗi không xác định (dự phòng cho các phiên bản mở rộng). */
} KinematicsDelta3DOFLinear_Status_t;

// Đối tượng quản lý trạng thái robot Delta 3DOF Linear (mọi dữ liệu nằm trong internal, chỉ thao tác qua API)
typedef struct {
    // Dữ liệu nội bộ — KHÔNG truy cập hoặc sửa trực tiếp từ bên ngoài thư viện
    struct {
        Kinematics_Float_t rangeBase;                       // Khoảng cách từ tâm đế tới khớp nối trụ dẫn hướng
        Kinematics_Float_t rangeEffector;                   // Khoảng cách từ tâm đầu công tác tới khớp nối tay thụ động
        Kinematics_Float_t rangeArm;                        // Chiều dài thanh tay thụ động
        Kinematics_Float_t Jx_i;                            // Tọa độ x khớp trụ theo hệ quy chiếu từng cánh tay
        Kinematics_Float_t virtualJx[DELTA3DOF_AXIS_COUNT]; // Tọa độ x các khớp ảo (trục 1..3) trong hệ global
        Kinematics_Float_t virtualJy[DELTA3DOF_AXIS_COUNT]; // Tọa độ y các khớp ảo (trục 1..3) trong hệ global
    } internal;
} KinematicsDelta3DOFLinear_t;

// Khởi tạo đối tượng robot với các thông số hình học và tính trước bảng cache tọa độ
KinematicsDelta3DOFLinear_Status_t KinematicsDelta3DOFLinear_Init(KinematicsDelta3DOFLinear_t *self,
                                                        Kinematics_Float_t rangeBase,
                                                        Kinematics_Float_t rangeEffector,
                                                        Kinematics_Float_t rangeArm);

// Cập nhật bán kính đế và tính lại các tham số hình học phụ thuộc
KinematicsDelta3DOFLinear_Status_t KinematicsDelta3DOFLinear_SetRangeBase(KinematicsDelta3DOFLinear_t *self, Kinematics_Float_t rangeBase);
// Lấy giá trị bán kính đế hiện tại của đối tượng robot
Kinematics_Float_t KinematicsDelta3DOFLinear_GetRangeBase(const KinematicsDelta3DOFLinear_t *self);

// Cập nhật bán kính đầu công tác và tính lại các tham số hình học phụ thuộc
KinematicsDelta3DOFLinear_Status_t KinematicsDelta3DOFLinear_SetRangeEffector(KinematicsDelta3DOFLinear_t *self, Kinematics_Float_t rangeEffector);
// Lấy giá trị bán kính đầu công tác hiện tại của đối tượng robot
Kinematics_Float_t KinematicsDelta3DOFLinear_GetRangeEffector(const KinematicsDelta3DOFLinear_t *self);

// Cập nhật chiều dài tay thụ động
KinematicsDelta3DOFLinear_Status_t KinematicsDelta3DOFLinear_SetRangeArm(KinematicsDelta3DOFLinear_t *self, Kinematics_Float_t rangeArm);
// Lấy giá trị chiều dài tay thụ động hiện tại của đối tượng robot
Kinematics_Float_t KinematicsDelta3DOFLinear_GetRangeArm(const KinematicsDelta3DOFLinear_t *self);

// Thuật toán động học nghịch (Inverse Kinematics)
uint8_t KinematicsDelta3DOFLinear_IK(const KinematicsDelta3DOFLinear_t *self,
                                     const Kinematics_Float_t *xTarget,
                                     const Kinematics_Float_t *yTarget,
                                     const Kinematics_Float_t *zTarget,
                                     Kinematics_Float_t *zJ1Target,
                                     Kinematics_Float_t *zJ2Target,
                                     Kinematics_Float_t *zJ3Target);
// Thuật toán động học thuận (Forward Kinematics)
uint8_t KinematicsDelta3DOFLinear_FK(const KinematicsDelta3DOFLinear_t *self,
                                     const Kinematics_Float_t *zJ1Target,
                                     const Kinematics_Float_t *zJ2Target,
                                     const Kinematics_Float_t *zJ3Target,
                                     Kinematics_Float_t *xTarget,
                                     Kinematics_Float_t *yTarget,
                                     Kinematics_Float_t *zTarget);


#endif // KINEMATICS_DELTA_3DOF_LINEAR_H
