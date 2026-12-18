# Tên thư viện đầu ra (lib<LIB_NAME>.a / lib<LIB_NAME>.so)
LIB_NAME := kinematics_delta_3dof_linear

# Công cụ biên dịch và đóng gói (hỗ trợ override khi cross-compile cho MCU)
CC ?= gcc
AR ?= ar
ARFLAGS ?= rcs
INSTALL ?= install

# Thư mục nguồn, header, build và đường dẫn cài đặt
INC_DIR := include
SRC_DIR := src
BUILD_DIR ?= build
OBJ_DIR := $(BUILD_DIR)/obj
PIC_OBJ_DIR := $(BUILD_DIR)/obj_pic
PREFIX ?= /usr/local

# Tùy chọn cấu hình build: release | debug, USE_DOUBLE=0 | 1
BUILD_TYPE ?= release
USE_DOUBLE ?= 0

# Danh sách file mã nguồn, object và file phụ thuộc header (.d)
SRCS := $(wildcard $(SRC_DIR)/*.c)
OBJS := $(patsubst $(SRC_DIR)/%.c,$(OBJ_DIR)/%.o,$(SRCS))
PIC_OBJS := $(patsubst $(SRC_DIR)/%.c,$(PIC_OBJ_DIR)/%.o,$(SRCS))
DEPS := $(OBJS:.o=.d) $(PIC_OBJS:.o=.d)

# Đường dẫn file thư viện tĩnh và thư viện động đầu ra
STATIC_LIB := $(BUILD_DIR)/lib$(LIB_NAME).a
SHARED_LIB := $(BUILD_DIR)/lib$(LIB_NAME).so

# Cờ biên dịch chuẩn C99 và cảnh báo nghiêm ngặt
WARN_FLAGS := -Wall -Wextra -Wpedantic
DEP_FLAGS := -MMD -MP
STD_FLAGS := -std=c99 -I$(INC_DIR)

# Chọn mức tối ưu hóa theo BUILD_TYPE
ifeq ($(BUILD_TYPE),debug)
	OPT_FLAGS := -O0 -g3
else
	OPT_FLAGS := -O2 -DNDEBUG
endif

# Bật độ chính xác double khi USE_DOUBLE=1
ifeq ($(USE_DOUBLE),1)
	PRECISION_FLAGS := -DKINEMATICS_USE_DOUBLE
else
	PRECISION_FLAGS :=
endif

# Tổng hợp toàn bộ cờ biên dịch (giữ nguyên CFLAGS do người dùng truyền thêm)
ALL_CFLAGS := $(STD_FLAGS) $(WARN_FLAGS) $(OPT_FLAGS) $(PRECISION_FLAGS) $(DEP_FLAGS) $(CFLAGS)

.PHONY: all static shared compile_commands install uninstall clean

# Target mặc định: biên dịch thư viện tĩnh (.a)
all: static

# Đóng gói thư viện tĩnh (.a)
static: $(STATIC_LIB)

# Đóng gói thư viện động (.so)
shared: $(SHARED_LIB)

# Tạo file thư viện tĩnh từ các object file
$(STATIC_LIB): $(OBJS) | $(BUILD_DIR)
	$(AR) $(ARFLAGS) $@ $^

# Tạo file thư viện động từ các object file biên dịch với -fPIC
$(SHARED_LIB): $(PIC_OBJS) | $(BUILD_DIR)
	$(CC) -shared $(LDFLAGS) -o $@ $^ -lm

# Biên dịch từng file .c sang .o cho thư viện tĩnh
$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(ALL_CFLAGS) -c $< -o $@

# Biên dịch từng file .c sang .o có -fPIC cho thư viện động
$(PIC_OBJ_DIR)/%.o: $(SRC_DIR)/%.c | $(PIC_OBJ_DIR)
	$(CC) $(ALL_CFLAGS) -fPIC -c $< -o $@

# Tạo các thư mục build khi chưa tồn tại
$(BUILD_DIR) $(OBJ_DIR) $(PIC_OBJ_DIR):
	mkdir -p $@

# Sinh file compile_commands.json để clangd/Zed nhận diện đầy đủ cờ biên dịch và đường dẫn include
compile_commands:
	@printf '[\n' > compile_commands.json
	@first=1; \
	for src in $(SRCS); do \
		if [ "$$first" -eq 0 ]; then printf ',\n' >> compile_commands.json; fi; \
		first=0; \
		printf '  {\n    "directory": "%s",\n    "command": "%s %s -c %s",\n    "file": "%s/%s"\n  }' \
			"$(CURDIR)" "$(CC)" "$(STD_FLAGS) $(WARN_FLAGS) $(OPT_FLAGS) $(PRECISION_FLAGS)" "$$src" "$(CURDIR)" "$$src" >> compile_commands.json; \
	done
	@printf '\n]\n' >> compile_commands.json

# Cài đặt header và thư viện tĩnh vào hệ thống (hỗ trợ DESTDIR cho đóng gói)
install: static
	$(INSTALL) -d $(DESTDIR)$(PREFIX)/include $(DESTDIR)$(PREFIX)/lib
	$(INSTALL) -m 644 $(INC_DIR)/*.h $(DESTDIR)$(PREFIX)/include/
	$(INSTALL) -m 644 $(STATIC_LIB) $(DESTDIR)$(PREFIX)/lib/

# Gỡ cài đặt header và thư viện tĩnh đã cài
uninstall:
	rm -f $(DESTDIR)$(PREFIX)/include/kinematics_delta_3dof_linear.h
	rm -f $(DESTDIR)$(PREFIX)/lib/lib$(LIB_NAME).a

# Dọn sạch thư mục build
clean:
	rm -rf $(BUILD_DIR)

# Nạp danh sách phụ thuộc header tự động sinh bởi -MMD -MP
-include $(DEPS)
