# microGPU cluster - Pico2 (RP2350) worker firmware, Pico SDK (C)
# ============================================================================
# 构建前提：
#   - pico-sdk 2.0.0+（支持 RP2350）源码已就位，环境变量 PICO_SDK_PATH 指向其根目录；
#   - arm-none-eabi-gcc、CMake、Ninja/Make 在 PATH；
#   - 本工程与 s3 master 固件共用 ../common/rt_cluster_protocol.h 协议定义。
#
# 典型构建（Windows PowerShell）：
#   cmake -G Ninja -B build -S .
#   cmake --build build
#   产物：build/pico2_worker.elf / .bin / .hex（picotool 直烧 elf）
# ============================================================================

cmake_minimum_required(VERSION 3.13)

# ---- 目标平台 / 板型 / 浮点 ABI（必须在 pico_sdk_import 之前生效） ----
# RP2350 = Cortex-M33(Arm, core0) + Hazard3 RISC-V(core1)。第一阶段单核 M33；
# core1 RISC-V 预留并行。平台选 rp2350-arm-s（M33 安全态），板型 pico2。
set(PICO_PLATFORM  rp2350-arm-s CACHE STRING "RP2350 core: arm-s(M33) / riscv")
set(PICO_BOARD     pico2        CACHE STRING "板型")
# M33 带 FPv5-SP 单精度 FPU：开硬浮点 ABI（调用约定按硬浮点传参），
# 比默认 softfp 少一次栈中转，光追热路径浮点调用更省。SDK 会据此加 -mfloat-abi=hard。
set(PICO_HARD_FLOAT_ABI 1 CACHE BOOL "hard-float ABI on M33")

# 主机侧暂未安装 C 编译器（gcc/cl），picotool / UF2 打包需主机编译器构建，
# 故本阶段先跳过 picotool 反汇编/签名与 UF2 输出，仅产出 .elf/.bin/.hex。
# 待补 MinGW-w64 或预编译 picotool 后，把下面两项置 0 即可恢复 UF2 拖盘烧录。
set(PICO_NO_PICOTOOL 1 CACHE BOOL "skip picotool (no host compiler yet)")
set(PICO_NO_UF2      1 CACHE BOOL "skip UF2 output (no host compiler yet)")

# 引入 pico-sdk（由 PICO_SDK_PATH 环境变量定位）
if(DEFINED ENV{PICO_SDK_PATH})
    include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
else()
    message(FATAL_ERROR "PICO_SDK_PATH 未设置：请指向 pico-sdk 2.0.0+ 根目录")
endif()

project(pico2_worker C CXX ASM)
pico_sdk_init()

# worker 槽位号：构建时 -DPICO_WORKER_ID=<n> 注入；两块板分别 0 / 1。
set(PICO_WORKER_ID 0 CACHE STRING "worker slot id (0..7)")
add_executable(pico2_worker
    src/main.c
)

# 标准输入输出：第一阶段 worker 不驱屏，板间协议走裸 UART0(GP0/1)；
# 调试期日志走 USB CDC（独立于协议口，不污染协议帧）。协议收发在 main.c 里用
# uart_write_blocking/uart_getc 直接操作 uart0，不经过 stdio，故 stdio_uart 关闭。
pico_enable_stdio_usb(pico2_worker 1)
pico_enable_stdio_uart(pico2_worker 0)

target_link_libraries(pico2_worker
    pico_stdlib
    hardware_uart
)

# 槽位号传给固件；其余浮点 ABI / mfpu 由 SDK 按平台统一注入。
target_compile_definitions(pico2_worker PRIVATE
    WORKER_ID=${PICO_WORKER_ID}
)

# 头文件：复用 master/common 协议定义
target_include_directories(pico2_worker PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../common
)

# 编译优化：对齐 S3 固件口径 -O2 + fast-math。
# 注意：-mfloat-abi / -mfpu 由 SDK 按 PICO_HARD_FLOAT_ABI 与平台统一注入，
# 此处不要重复追加浮点 ABI 选项（SDK 注释：float-abi 顺序错误会让 GCC 误选 softvfp）。
target_compile_options(pico2_worker PRIVATE
    -O2
    -ffast-math
    -fno-math-errno
    -Wall
    -Wno-unused-parameter
)

pico_add_extra_outputs(pico2_worker)
