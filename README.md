# Kinematics Robot Delta 3DOF Linear (C99)

Thư viện **C99** thuần, **zero-malloc**, gọn nhẹ dành cho bài toán động học robot **Delta 3DOF Linear** (3 trục dẫn hướng tuyến tính), thiết kế cho hệ thống nhúng (MCU) và Linux.

## Cấu trúc thư mục

- `include/kinematics_delta_3dof_linear.h` — Header public duy nhất cần `#include`.
- `src/kinematics_core.c` — Cài đặt lõi khởi tạo, kiểm tra tham số và động học.
- `src/kinematics_math.h` — Hằng số và hàm toán học nội bộ.
- `Makefile` — Build thư viện tĩnh (`.a`), thư viện động (`.so`) và `compile_commands.json`.

## Build thư viện

```bash
# Build thư viện tĩnh (build/libkinematics_delta_3dof_linear.a)
make

# Build thư viện động (build/libkinematics_delta_3dof_linear.so)
make shared

# Chọn độ chính xác double hoặc chế độ debug
make USE_DOUBLE=1
make BUILD_TYPE=debug

# Cross-compile cho vi điều khiển ARM Cortex-M
make CC=arm-none-eabi-gcc AR=arm-none-eabi-ar

# Sinh compile_commands.json cho clangd / IDE
make compile_commands

# Dọn thư mục build
make clean
```

Hoặc nhúng trực tiếp vào dự án MCU/CMake: thêm `include/` vào include path, biên dịch `src/kinematics_core.c` cùng chuẩn `-std=c99` và link với `-lm`.

## Tùy chọn biên dịch (Macros)

| Macro | Mặc định | Ý nghĩa |
| :--- | :--- | :--- |
| `KINEMATICS_USE_DOUBLE` | Tắt (`float`) | Dùng `double` cho `Kinematics_Float_t` và các hàm toán học. |
| `KINEMATICS_DELTA3DOF_LINEAR_UP` | Tắt (`DOWN`) | Cấu hình nhánh nghiệm đầu công tác nằm phía trên khớp trượt. |
| `KINEMATICS_SQRT`, `KINEMATICS_SIN`, `KINEMATICS_COS`, `KINEMATICS_ATAN2`, `KINEMATICS_FABS` | `math.h` | Cho phép override bằng hàm tối ưu trên MCU (CMSIS-DSP, CORDIC...). |

## Ví dụ sử dụng

```c
#include <stdio.h>
#include <kinematics_delta_3dof_linear.h>

int main(void) {
    KinematicsDelta3DOFLinear_t robot;

    // Khởi tạo robot: rangeBase = 100, rangeEffector = 30, rangeArm = 200
    uint8_t err = KinematicsDelta3DOFLinear_Init(&robot, 100.0f, 30.0f, 200.0f);
    if (err != KINEMATICS_ERROR_NONE) {
        printf("Init failed: %u\n", err);
        return 1;
    }

    // Giải động học nghịch (IK) cho điểm mục tiêu (x, y, z)
    Kinematics_Float_t x = 10.0f, y = -15.0f, z = -250.0f; // mm
    Kinematics_Float_t zJ1 = 0.0f, zJ2 = 0.0f, zJ3 = 0.0f; // mm

    Kinematics_Float_t xFK = 0, yFK = 0, zFK = 0;


    err = KinematicsDelta3DOFLinear_IK(&robot, &x, &y, &z, &zJ1, &zJ2, &zJ3);
    if (err != KINEMATICS_ERROR_NONE) {
        printf("IK failed: %u\n", err);
    }

    err = KinematicsDelta3DOFLinear_FK(&robot, &zJ1, &zJ2, &zJ3, &x_FK, &y_FK, &z_FK);
    if (err == KINEMATICS_ERROR_NONE) {
        printf("FK failed: %u\n", err);
    }
    
    printf("x_example=%.3f, y_example=%.3f, z_example=%.3f\n", z, y, z);
    printf("zJ1=%.3f, zJ2=%.3f, zJ3=%.3f\n", zJ1, zJ2, zJ3);
    printf("x_FK=%.3f, y_FK=%.3f, z_FK=%.3f\n", z_FK, y_FK, z_FK);
    return 0;
}
```

Biên dịch và chạy ví dụ sau khi đã chạy `make`:

```bash
gcc -std=c99 -Iinclude main.c build/libkinematics_delta_3dof_linear.a -lm -o demo && ./demo
```

## Tóm tắt API

> Mọi trường trong `KinematicsDelta3DOFLinear_t.internal` là dữ liệu nội bộ — chỉ đọc/ghi thông qua các hàm API dưới đây để giữ đồng bộ cache hình học.

- `KinematicsDelta3DOFLinear_Init(self, rangeBase, rangeEffector, rangeArm)` — Khởi tạo và kiểm tra ràng buộc hình học: `rangeBase > rangeEffector >= 0` và `rangeArm > (rangeBase - rangeEffector)`.
- `KinematicsDelta3DOFLinear_SetRangeBase` / `GetRangeBase`
- `KinematicsDelta3DOFLinear_SetRangeEffector` / `GetRangeEffector`
- `KinematicsDelta3DOFLinear_SetRangeArm` / `GetRangeArm`
- `KinematicsDelta3DOFLinear_IK(self, &x, &y, &z, &zJ1, &zJ2, &zJ3)` — Tính vị trí 3 khớp trượt từ tọa độ đầu công tác.
- `KinematicsDelta3DOFLinear_FK(self, &zJ1, &zJ2, &zJ3, &x, &y, &z)` — Tính tọa độ đầu công tác từ 3 khớp trượt *(đang hoàn thiện)*.

### Mã lỗi trả về (`KinematicsDelta3DOFLinear_Status_t`)

- `KINEMATICS_ERROR_NONE` (`0`): Thành công.
- `KINEMATICS_ERROR_INVALID_ARGUMENTS`: Con trỏ `NULL` hoặc giá trị `NaN`/`Inf`.
- `KINEMATICS_ERROR_INVALID_PARAM`: Tham số hình học vi phạm ràng buộc vật lý/suy biến.
- `KINEMATICS_ERROR_OUT_OF_WORKSPACE`: Điểm mục tiêu nằm ngoài vùng làm việc.
- `KINEMATICS_ERROR_DIVIDE_BY_ZERO`: Cấu hình suy biến chia cho 0.
- `KINEMATICS_ERROR_UNKNOWN`: Lỗi không xác định.

## Giấy phép

Phát hành theo giấy phép **MIT** — xem chi tiết tại [LICENSE](LICENSE).
