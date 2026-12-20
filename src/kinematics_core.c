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
    // Kiểm tra các con trỏ đối tượng, đầu vào và đầu ra
    if (self == NULL || xTarget == NULL || yTarget == NULL || zTarget == NULL ||
        zJ1Target == NULL || zJ2Target == NULL || zJ3Target == NULL) {
        // Trả về lỗi con trỏ NULL
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Lấy chiều dài tay thụ động L từ tham số robot
    const Kinematics_Float_t lengthL = self->internal.rangeArm;
    // Kiểm tra tính hợp lệ của bộ tham số hình học trong đối tượng robot
    const uint8_t paramStatus = KinematicsDelta3DOFLinear_ValidateParams(self->internal.rangeBase,
                                                                         self->internal.rangeEffector,
                                                                         lengthL);
    // Thoát sớm nếu đối tượng chưa khởi tạo hoặc tham số bị sai lệch (đảm bảo R = a - b > 0)
    if (paramStatus != KINEMATICS_ERROR_NONE) {
        // Trả về mã lỗi tham số tương ứng
        return paramStatus;
    }

    // Đọc tọa độ X đầu vào vào biến cục bộ để đảm bảo an toàn khi trùng con trỏ
    const Kinematics_Float_t xE0 = *xTarget;
    // Đọc tọa độ Y đầu vào vào biến cục bộ
    const Kinematics_Float_t yE0 = *yTarget;
    // Đọc tọa độ Z đầu vào vào biến cục bộ
    const Kinematics_Float_t zE0 = *zTarget;

    // Chặn các giá trị tọa độ mục tiêu không hữu hạn (NaN hoặc +/-Inf)
    if (!isfinite(xE0) || !isfinite(yE0) || !isfinite(zE0)) {
        // Trả về lỗi đối số không hợp lệ
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Tính bán kính hiệu dụng R = a - b
    const Kinematics_Float_t radiusR = self->internal.rangeBase - self->internal.rangeEffector;
    // Tính trước bình phương chiều dài tay thụ động L^2
    const Kinematics_Float_t armSq = sqr(lengthL);
    // Tính ngưỡng sai số số học cho phép tại biên tầm với
    const Kinematics_Float_t deltaEps = armSq * KINEMATICS_EPS_SCALE;

    // Bộ đệm tọa độ điểm mục tiêu sau phép quay thụ động về hệ từng cánh tay
    Kinematics_Float_t pointTarget[3] = {KF(0.0), KF(0.0), KF(0.0)};
    // Bộ đệm tạm vị trí 3 khớp trượt trước khi ghi đồng loạt ra đầu ra
    Kinematics_Float_t zOut[DELTA3DOF_AXIS_COUNT] = {KF(0.0), KF(0.0), KF(0.0)};

    // Lặp tính vị trí khớp trượt cho từng cánh tay (0..2)
    for (uint8_t i = 0; i < DELTA3DOF_AXIS_COUNT; i++) {
        // Xoay điểm mục tiêu về hệ quy chiếu cục bộ của cánh tay thứ i
        Passive_Rotation_120(&xE0, &yE0, &zE0, &_ROBOT_DELTA_3DOF_PHI[i],
                             &pointTarget[0], &pointTarget[1], &pointTarget[2]);

        // Tính biệt thức delta = L^2 - (R - xE0_i)^2 - yE0_i^2
        Kinematics_Float_t delta =
            armSq - sqr(radiusR - pointTarget[0]) - sqr(pointTarget[1]);
        // Chặn trường hợp tràn số (Inf/NaN) khi tọa độ mục tiêu quá lớn
        if (!isfinite(delta)) {
            // Trả về lỗi ngoài vùng làm việc nếu biệt thức không hữu hạn
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }

        // Kiểm tra điểm mục tiêu nằm trong tầm với của cánh tay thứ i
        if (delta < KF(0.0)) {
            // Kẹp về 0 nếu giá trị âm chỉ do sai số làm tròn tại biên tiếp xúc
            if (delta > -deltaEps) {
                // Gán delta về 0 để tính nghiệm biên hợp lệ
                delta = KF(0.0);
            } else {
                // Trả về lỗi ngoài vùng làm việc khi thanh thụ động không vươn tới
                return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
            }
        }

#ifdef KINEMATICS_DELTA3DOF_LINEAR_UP
        // Nhánh UP: khớp trượt nằm phía dưới đầu công tác
        const Kinematics_Float_t lengthJiJiVirt = -KINEMATICS_SQRT(delta);
#else
        // Nhánh mặc định DOWN: khớp trượt nằm phía trên đầu công tác
        const Kinematics_Float_t lengthJiJiVirt = KINEMATICS_SQRT(delta);
#endif

        // Lưu tạm vị trí khớp trượt thứ i sau khi cộng với độ cao cục bộ
        zOut[i] = pointTarget[2] + lengthJiJiVirt;
        // Kiểm tra kết quả khớp trượt có hữu hạn trước khi tiếp tục
        if (!isfinite(zOut[i])) {
            // Trả về lỗi ngoài vùng làm việc nếu vị trí khớp không hữu hạn
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
    }

    // Ghi đồng loạt vị trí khớp trượt 1 sau khi cả 3 nhánh đều hợp lệ
    *zJ1Target = zOut[0];
    // Ghi đồng loạt vị trí khớp trượt 2 sau khi cả 3 nhánh đều hợp lệ
    *zJ2Target = zOut[1];
    // Ghi đồng loạt vị trí khớp trượt 3 sau khi cả 3 nhánh đều hợp lệ
    *zJ3Target = zOut[2];

    // Trả về trạng thái tính toán động học nghịch thành công
    return KINEMATICS_ERROR_NONE;
}

uint8_t KinematicsDelta3DOFLinear_FK(const KinematicsDelta3DOFLinear_t * const self,
                                     const Kinematics_Float_t * const zJ1Target,
                                     const Kinematics_Float_t * const zJ2Target,
                                     const Kinematics_Float_t * const zJ3Target,
                                     Kinematics_Float_t * const xTarget,
                                     Kinematics_Float_t * const yTarget,
                                     Kinematics_Float_t * const zTarget) {
    // Kiểm tra các con trỏ đối tượng, đầu vào và đầu ra
    if (self == NULL || zJ1Target == NULL || zJ2Target == NULL || zJ3Target == NULL ||
        xTarget == NULL || yTarget == NULL || zTarget == NULL) {
        // Trả về lỗi con trỏ NULL
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Lấy chiều dài tay thụ động L từ tham số robot
    const Kinematics_Float_t lengthL = self->internal.rangeArm;
    // Kiểm tra tính hợp lệ của bộ tham số hình học trong đối tượng robot
    const uint8_t paramStatus = KinematicsDelta3DOFLinear_ValidateParams(self->internal.rangeBase,
                                                                         self->internal.rangeEffector,
                                                                         lengthL);
    // Thoát sớm nếu đối tượng chưa khởi tạo hoặc tham số bị sai lệch (đảm bảo R = a - b > 0)
    if (paramStatus != KINEMATICS_ERROR_NONE) {
        // Trả về mã lỗi tham số tương ứng
        return paramStatus;
    }

    // Đọc vị trí khớp trượt 1 vào biến cục bộ để đảm bảo an toàn khi trùng con trỏ
    const Kinematics_Float_t zJ1 = *zJ1Target;
    // Đọc vị trí khớp trượt 2 vào biến cục bộ
    const Kinematics_Float_t zJ2 = *zJ2Target;
    // Đọc vị trí khớp trượt 3 vào biến cục bộ
    const Kinematics_Float_t zJ3 = *zJ3Target;

    // Chặn các giá trị vị trí khớp trượt không hữu hạn (NaN hoặc +/-Inf)
    if (!isfinite(zJ1) || !isfinite(zJ2) || !isfinite(zJ3)) {
        // Trả về lỗi đối số không hợp lệ
        return KINEMATICS_ERROR_INVALID_ARGUMENTS;
    }

    // Bước 1: tính bán kính hiệu dụng R = a - b
    const Kinematics_Float_t radiusR = self->internal.rangeBase - self->internal.rangeEffector;

    // Bước 2 (3.3): dời gốc trục Z về zJ1, tính độ chênh cao khớp trượt 2 so với khớp trượt 1
    const Kinematics_Float_t u2 = zJ2 - zJ1;
    // Bước 2 (3.3): tính độ chênh cao khớp trượt 3 so với khớp trượt 1
    const Kinematics_Float_t u3 = zJ3 - zJ1;

    // Bước 5 (3.11): tính hệ số tự do A = -(u2^2 + u3^2) / (6 * R) từ kết quả khử Bước 3-4
    const Kinematics_Float_t coeffA = -(sqr(u2) + sqr(u3)) / (KF(6.0) * radiusR);
    // Bước 5 (3.11): tính hệ số góc B = (u2 + u3) / (3 * R) biểu diễn xE0 = A + B * zTilde
    const Kinematics_Float_t coeffB = (u2 + u3) / (KF(3.0) * radiusR);
    // Bước 5 (3.12): tính hệ số tự do C = (u2^2 - u3^2) / (2 * sqrt(3) * R) từ kết quả khử Bước 3-4
    const Kinematics_Float_t coeffC = (sqr(u2) - sqr(u3)) / (KF(2.0) * _sqrt3 * radiusR);
    // Bước 5 (3.12): tính hệ số góc D = (u3 - u2) / (sqrt(3) * R) biểu diễn yE0 = C + D * zTilde
    const Kinematics_Float_t coeffD = (u3 - u2) / (_sqrt3 * radiusR);

    // Bước 6 (3.13): đặt A' = A - R để thay xE0 - R = A' + B * zTilde vào mặt cầu 1
    const Kinematics_Float_t coeffAPrime = coeffA - radiusR;
    // Bước 6 (3.15): tính hệ số bậc hai alpha = B^2 + D^2 + 1 (>= 1)
    const Kinematics_Float_t alpha = sqr(coeffB) + sqr(coeffD) + KF(1.0);
    // Bước 6 (3.15): tính nửa hệ số bậc nhất beta = A' * B + C * D
    const Kinematics_Float_t beta = coeffAPrime * coeffB + coeffC * coeffD;
    // Bước 6 (3.15): tính hệ số tự do gamma = A'^2 + C^2 - L^2
    const Kinematics_Float_t gamma = sqr(coeffAPrime) + sqr(coeffC) - sqr(lengthL);

    // Bước 7 (3.16): tính biệt thức rút gọn delta' = beta^2 - alpha * gamma
    Kinematics_Float_t deltaPrime = sqr(beta) - alpha * gamma;
    // Chặn trường hợp tràn số (Inf/NaN) khi độ lệch zJ giữa các khớp quá lớn
    if (!isfinite(deltaPrime)) {
        // Trả về lỗi ngoài vùng làm việc nếu giá trị trung gian không hữu hạn
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

    // Tính ngưỡng sai số số học cho phép tại biên tiếp xúc ba mặt cầu
    const Kinematics_Float_t deltaEps = sqr(lengthL) * KINEMATICS_EPS_SCALE;

    // Bước 7: kiểm tra sự tồn tại giao điểm thực của ba mặt cầu
    if (deltaPrime < KF(0.0)) {
        // Kẹp về 0 nếu giá trị âm chỉ do sai số làm tròn tại biên tiếp xúc
        if (deltaPrime > -deltaEps) {
            // Gán delta' về 0 để tính nghiệm kép hợp lệ
            deltaPrime = KF(0.0);
        } else {
            // Trả về lỗi ngoài vùng làm việc khi ba mặt cầu không giao nhau
            return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
        }
    }

#ifdef KINEMATICS_DELTA3DOF_LINEAR_UP
    // Bước 7 (3.16): đầu công tác E0 nằm trên các khớp trượt, chọn dấu +
    const Kinematics_Float_t zTilde = (-beta + KINEMATICS_SQRT(deltaPrime)) / alpha;
#else
    // Bước 7 (3.16): đầu công tác E0 nằm dưới các khớp trượt, chọn dấu -
    const Kinematics_Float_t zTilde = (-beta - KINEMATICS_SQRT(deltaPrime)) / alpha;
#endif

    // Ngưỡng sai số cho phép khi kiểm tra tính nhất quán nhánh trên cả ba cánh tay
    const Kinematics_Float_t zBranchEps = lengthL * KINEMATICS_EPS_SCALE;

#ifdef KINEMATICS_DELTA3DOF_LINEAR_UP
    // Bước 8 (3.17): đảm bảo zTilde >= 0, zTilde - u2 >= 0, zTilde - u3 >= 0 cho nhánh E0 nằm trên
    if ((zTilde < -zBranchEps) || ((zTilde - u2) < -zBranchEps) || ((zTilde - u3) < -zBranchEps)) {
        // Trả về lỗi ngoài vùng làm việc nếu nghiệm vi phạm cấu hình nhánh UP
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }
#else
    // Bước 8 (3.17): đảm bảo zTilde <= 0, zTilde - u2 <= 0, zTilde - u3 <= 0 cho nhánh E0 nằm dưới
    if ((zTilde > zBranchEps) || ((zTilde - u2) > zBranchEps) || ((zTilde - u3) > zBranchEps)) {
        // Trả về lỗi ngoài vùng làm việc nếu nghiệm vi phạm cấu hình nhánh DOWN
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }
#endif

    // Bước 8 (3.18): tính tọa độ xE0 = A + B * zTilde vào biến tạm
    const Kinematics_Float_t xE0 = coeffA + coeffB * zTilde;
    // Bước 8 (3.18): tính tọa độ yE0 = C + D * zTilde vào biến tạm
    const Kinematics_Float_t yE0 = coeffC + coeffD * zTilde;
    // Bước 8 (3.18): cộng trả gốc zJ1 để thu được zE0 = zJ1 + zTilde trong hệ quy chiếu gốc
    const Kinematics_Float_t zE0 = zJ1 + zTilde;

    // Kiểm tra các tọa độ đầu ra có hữu hạn trước khi ghi ra con trỏ đích
    if (!isfinite(xE0) || !isfinite(yE0) || !isfinite(zE0)) {
        // Trả về lỗi ngoài vùng làm việc nếu kết quả tọa độ không hữu hạn
        return KINEMATICS_ERROR_OUT_OF_WORKSPACE;
    }

    // Ghi đồng loạt tọa độ xE0 sau khi toàn bộ phép tính hợp lệ
    *xTarget = xE0;
    // Ghi đồng loạt tọa độ yE0 sau khi toàn bộ phép tính hợp lệ
    *yTarget = yE0;
    // Ghi đồng loạt tọa độ zE0 sau khi toàn bộ phép tính hợp lệ
    *zTarget = zE0;

    // Trả về trạng thái tính toán động học thuận thành công
    return KINEMATICS_ERROR_NONE;
}
