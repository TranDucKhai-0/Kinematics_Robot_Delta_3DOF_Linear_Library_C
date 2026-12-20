#include <kinematics_delta_3dof_linear.h>
#include <stddef.h>
#include <stdint.h>
#include "kinematics_math.h"

const static int8_t _ROBOT_DELTA_3DOF_PHI[3] = {0, 120, -120};

// Tính trước các tọa độ hình học không đổi sau khi tham số đế hoặc đầu công tác thay đổi
static void KinematicsDelta3DOFLinear_UpdateCache(KinematicsDelta3DOFLinear_t * const self) {
    // Lưu tọa độ x khớp trụ theo hệ quy chiếu từng cánh tay
    self->internal.Jx_i = self->internal.rangeBase;

    // Tính tọa độ khớp ảo trục 1 tại góc 0 độ trong hệ quy chiếu global
    self->internal.virtualJx[0] = self->internal.rangeBase - self->internal.rangeEffector;
    // Khớp ảo trục 1 nằm trên trục X nên tọa độ y bằng 0
    self->internal.virtualJy[0] = KF(0.0);

    // Tính tọa độ khớp ảo trục 2 tại góc +120 độ trong hệ quy chiếu global
    self->internal.virtualJx[1] = self->internal.virtualJx[0] * _cos120;
    // Thành phần y khớp ảo trục 2 tại góc +120 độ
    self->internal.virtualJy[1] = self->internal.virtualJx[0] * _sin120;

    // Tính tọa độ khớp ảo trục 3 tại góc -120 độ trong hệ quy chiếu global
    self->internal.virtualJx[2] = self->internal.virtualJx[0] * _cos120;
    // Thành phần y khớp ảo trục 3 tại góc -120 độ
    self->internal.virtualJy[2] = -self->internal.virtualJx[0] * _sin120;
}

// Kiểm tra đầy đủ tính hợp lệ số học và hình học của bộ tham số robot Delta 3DOF Linear
static uint8_t KinematicsDelta3DOFLinear_ValidateParams(Kinematics_Float_t rangeBase,
                                                        Kinematics_Float_t rangeEffector,
                                                        Kinematics_Float_t rangeArm) {
    // Chặn các giá trị không hữu hạn (NaN hoặc +/-Inf)
    if (!isfinite(rangeBase) || !isfinite(rangeEffector) || !isfinite(rangeArm)) {
        // Trả về lỗi đối số không hợp lệ
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Kiểm tra các kích thước hình học cơ bản không âm và dương hợp lý
    if ((rangeBase <= KF(0.0)) || (rangeEffector < KF(0.0)) || (rangeArm <= KF(0.0))) {
        // Trả về lỗi tham số không hợp lệ
        return KINEMATICS_ERROR_INVALID_PARAM;
    }

    // Tính bán kính hiệu dụng từ tâm đế tới tâm đầu công tác (R = a - b)
    const Kinematics_Float_t effectiveRadius = rangeBase - rangeEffector;

    // Đảm bảo bán kính đế lớn hơn bán kính đầu công tác để tránh chập 3 khớp ảo (chia 0 ở FK)
    if (effectiveRadius <= KINEMATICS_EPS_SCALE) {
        // Trả về lỗi tham số hình học suy biến
        return KINEMATICS_ERROR_INVALID_PARAM;
    }

    // Đảm bảo tay thụ động dài hơn bán kính hiệu dụng để tồn tại vùng làm việc quanh tâm (tránh singularity)
    if (rangeArm <= (effectiveRadius + KINEMATICS_EPS_SCALE)) {
        // Trả về lỗi tham số không tạo được vùng làm việc hợp lệ
        return KINEMATICS_ERROR_INVALID_PARAM;
    }

    // Bộ tham số thỏa mãn đầy đủ điều kiện hình học của robot
    return KINEMATICS_ERROR_NONE;
}

uint8_t KinematicsDelta3DOFLinear_Init(KinematicsDelta3DOFLinear_t * const self,
                                       Kinematics_Float_t rangeBase,
                                       Kinematics_Float_t rangeEffector,
                                       Kinematics_Float_t rangeArm) {
    // Kiểm tra con trỏ đối tượng đầu vào
    if (self == NULL) {
        // Trả về lỗi con trỏ NULL
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Kiểm tra đầy đủ điều kiện số học và ràng buộc hình học của bộ tham số
    const uint8_t status =
        KinematicsDelta3DOFLinear_ValidateParams(rangeBase, rangeEffector, rangeArm);
    // Thoát sớm nếu bộ tham số không tạo thành cấu hình robot hợp lệ
    if (status != KINEMATICS_ERROR_NONE) {
        // Trả về mã lỗi tương ứng
        return status;
    }

    // Gán các tham số hình học vào vùng dữ liệu nội bộ
    self->internal.rangeBase = rangeBase;
    // Lưu bán kính đầu công tác
    self->internal.rangeEffector = rangeEffector;
    // Lưu chiều dài tay thụ động
    self->internal.rangeArm = rangeArm;

    // Cập nhật toàn bộ tọa độ cache phụ thuộc
    KinematicsDelta3DOFLinear_UpdateCache(self);

    // Trả về trạng thái khởi tạo thành công
    return KINEMATICS_ERROR_NONE;
}

uint8_t KinematicsDelta3DOFLinear_SetRangeBase(KinematicsDelta3DOFLinear_t * const self, Kinematics_Float_t rangeBase) {
    // Kiểm tra con trỏ đối tượng đầu vào
    if (self == NULL) {
        // Trả về lỗi con trỏ NULL
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Kiểm tra ràng buộc hình học của bán kính đế mới với các tham số hiện tại trước khi ghi
    const uint8_t status =
        KinematicsDelta3DOFLinear_ValidateParams(rangeBase, self->internal.rangeEffector, self->internal.rangeArm);
    // Giữ nguyên trạng thái cũ nếu giá trị mới phá vỡ điều kiện hình học
    if (status != KINEMATICS_ERROR_NONE) {
        // Trả về mã lỗi tương ứng
        return status;
    }

    // Cập nhật bán kính đế mới
    self->internal.rangeBase = rangeBase;
    // Tính lại các tọa độ cache phụ thuộc vào bán kính đế
    KinematicsDelta3DOFLinear_UpdateCache(self);

    // Trả về trạng thái thành công
    return KINEMATICS_ERROR_NONE;
}

Kinematics_Float_t KinematicsDelta3DOFLinear_GetRangeBase(const KinematicsDelta3DOFLinear_t * const self) {
    // Kiểm tra con trỏ đối tượng trước khi truy xuất
    if (self == NULL) {
        // Trả về 0 nếu con trỏ không hợp lệ
        return KF(0.0);
    }

    // Trả về giá trị bán kính đế hiện tại
    return self->internal.rangeBase;
}

uint8_t KinematicsDelta3DOFLinear_SetRangeEffector(KinematicsDelta3DOFLinear_t * const self, Kinematics_Float_t rangeEffector) {
    // Kiểm tra con trỏ đối tượng đầu vào
    if (self == NULL) {
        // Trả về lỗi con trỏ NULL
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Kiểm tra ràng buộc hình học của bán kính đầu công tác mới với các tham số hiện tại trước khi ghi
    const uint8_t status =
        KinematicsDelta3DOFLinear_ValidateParams(self->internal.rangeBase, rangeEffector, self->internal.rangeArm);
    // Giữ nguyên trạng thái cũ nếu giá trị mới phá vỡ điều kiện hình học
    if (status != KINEMATICS_ERROR_NONE) {
        // Trả về mã lỗi tương ứng
        return status;
    }

    // Cập nhật bán kính đầu công tác mới
    self->internal.rangeEffector = rangeEffector;
    // Tính lại các tọa độ cache phụ thuộc vào bán kính đầu công tác
    KinematicsDelta3DOFLinear_UpdateCache(self);

    // Trả về trạng thái thành công
    return KINEMATICS_ERROR_NONE;
}

Kinematics_Float_t KinematicsDelta3DOFLinear_GetRangeEffector(const KinematicsDelta3DOFLinear_t * const self) {
    // Kiểm tra con trỏ đối tượng trước khi truy xuất
    if (self == NULL) {
        // Trả về 0 nếu con trỏ không hợp lệ
        return KF(0.0);
    }

    // Trả về giá trị bán kính đầu công tác hiện tại
    return self->internal.rangeEffector;
}

uint8_t KinematicsDelta3DOFLinear_SetRangeArm(KinematicsDelta3DOFLinear_t * const self, Kinematics_Float_t rangeArm) {
    // Kiểm tra con trỏ đối tượng đầu vào
    if (self == NULL) {
        // Trả về lỗi con trỏ NULL
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Kiểm tra ràng buộc hình học của chiều dài tay mới với các tham số hiện tại trước khi ghi
    const uint8_t status =
        KinematicsDelta3DOFLinear_ValidateParams(self->internal.rangeBase, self->internal.rangeEffector, rangeArm);
    // Giữ nguyên trạng thái cũ nếu giá trị mới phá vỡ điều kiện hình học
    if (status != KINEMATICS_ERROR_NONE) {
        // Trả về mã lỗi tương ứng
        return status;
    }

    // Cập nhật chiều dài tay thụ động mới (không ảnh hưởng cache khớp đế/ảo)
    self->internal.rangeArm = rangeArm;

    // Trả về trạng thái thành công
    return KINEMATICS_ERROR_NONE;
}

Kinematics_Float_t KinematicsDelta3DOFLinear_GetRangeArm(const KinematicsDelta3DOFLinear_t * const self) {
    // Kiểm tra con trỏ đối tượng trước khi truy xuất
    if (self == NULL) {
        // Trả về 0 nếu con trỏ không hợp lệ
        return KF(0.0);
    }

    // Trả về chiều dài tay thụ động hiện tại
    return self->internal.rangeArm;
}

uint8_t KinematicsDelta3DOFLinear_IK(const KinematicsDelta3DOFLinear_t * const self,
                                     const Kinematics_Float_t * const xTarget,
                                     const Kinematics_Float_t * const yTarget,
                                     const Kinematics_Float_t * const zTarget,
                                     Kinematics_Float_t * const zJ1Target,
                                     Kinematics_Float_t * const zJ2Target,
                                     Kinematics_Float_t * const zJ3Target) {
  // Kiểm tra con trỏ đối tượng đầu vào
  if (self == NULL || xTarget == NULL || yTarget == NULL || zTarget == NULL ||
      zJ1Target == NULL || zJ2Target == NULL || zJ3Target == NULL) {
    // Trả về lỗi con trỏ NULL
    return KINEMATICS_ERROR_INVALID_ARGUMENTS;
  }

  // Kiểm tra tính hợp lệ của bộ tham số hình học trong đối tượng robot
  const uint8_t paramStatus = KinematicsDelta3DOFLinear_ValidateParams(self->internal.rangeBase,
                                                                       self->internal.rangeEffector,
                                                                       self->internal.rangeArm);
  // Thoát sớm nếu đối tượng chưa khởi tạo hoặc tham số bị sai lệch (đảm bảo R = a - b > 0)
  if (paramStatus != KINEMATICS_ERROR_NONE) {
      // Trả về mã lỗi tham số tương ứng
      return paramStatus;
  }

  Kinematics_Float_t pointTarget[3] = {0}; // x, y, z
  // Mảng con trỏ hằng trỏ tới 3 biến đầu ra vị trí khớp trượt
  Kinematics_Float_t * const zJiTarget[3] = {zJ1Target, zJ2Target, zJ3Target};

  uint8_t i;
  for (i = 0; i < 3; i++) {
    // xoay điểm mục tiêu về hệ từng cánh tay
    Passive_Rotation_120(xTarget, yTarget, zTarget, &_ROBOT_DELTA_3DOF_PHI[i],
                         &pointTarget[0], &pointTarget[1], &pointTarget[2]);

    Kinematics_Float_t delta =
        sqr(self->internal.rangeArm) - /* L^2 */
        sqr(self->internal.rangeBase - self->internal.rangeEffector - pointTarget[0]) - /* (a - b - xE0)^2 */
        sqr(pointTarget[1]); /* (yE0)^2 */

    // Tránh NaN khi điểm mục tiêu nằm ngoài tầm với (workspace)
    if (delta < 0.0f) {
      return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

#ifdef KINEMATICS_DELTA3DOF_LINEAR_UP
        Kinematics_Float_t lengthJiJiVirt = -KINEMATICS_SQRT(delta);
#else  // KINEMATICS_DELTA3DOF_LINEAR_DOWN
        Kinematics_Float_t lengthJiJiVirt = KINEMATICS_SQRT(delta);
#endif //

        *zJiTarget[i] = pointTarget[2] + lengthJiJiVirt;
    }

    // Chưa triển khai công thức động học nghịch, tạm trả về trạng thái hợp lệ
    return KINEMATICS_ERROR_NONE;
}

uint8_t KinematicsDelta3DOFLinear_FK(const KinematicsDelta3DOFLinear_t * const self,
                                     const Kinematics_Float_t * const zJ1Target,
                                     const Kinematics_Float_t * const zJ2Target,
                                     const Kinematics_Float_t * const zJ3Target,
                                     Kinematics_Float_t * const xTarget,
                                     Kinematics_Float_t * const yTarget,
                                     Kinematics_Float_t * const zTarget) {
  // Kiểm tra con trỏ đối tượng đầu vào
  if (self == NULL) {
    // Trả về lỗi con trỏ NULL
    return KINEMATICS_ERROR_INVALID_ARGUMENTS;
  }

  // Chưa triển khai công thức động học thuận, tạm trả về trạng thái hợp lệ
  return KINEMATICS_ERROR_NONE;
}
