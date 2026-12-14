# -----------------------------------------------------------------------------
# X-HiBer-Driver-IMU
#
# 通用 IMU 驱动库：一个 IMU 一个对象（独占持有），类封装 + C 兼容层。
# 型号扩展 = 继承 XH::IMU::v1::Device 覆写虚接口；当前内置 BMI088。
#
# 模块（只建当前真正需要的）：
#   xhiber_imu        独占登记 + Device 基类 + C 兼容层 + BMI088 实现
#
# BSP（可选）：
#   hal1              STM32 HAL 现成绑定（工程里有 stm32cubemx 目标时自动编入）
#
# 依赖：仅 X-HiBer-OS 的 xh_def.h（状态码/断言/屏障），无 OS 硬依赖。
# 用法：
#   set(XH_IMU_LIB_TYPE "STATIC" CACHE STRING "" FORCE)
#   add_subdirectory(submodules/X-HiBer-Driver-IMU)
#   target_link_libraries(app PRIVATE xhiber_imu)
# -----------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.20)

project(X-HiBer-Driver-IMU VERSION 0.1.0 LANGUAGES C CXX)

set(XH_IMU_LIB_TYPE "STATIC" CACHE STRING "X-HiBer-Driver-IMU library type: STATIC or OBJECT")
set_property(CACHE XH_IMU_LIB_TYPE PROPERTY STRINGS STATIC OBJECT)

set(XH_IMU_HAL_VERSION "1" CACHE STRING "STM32 HAL version: 1 active, 2 reserved")

# 主机测试（假器件，不依赖硬件）；交叉编译时保持 OFF
option(XH_IMU_BUILD_TESTS "Build host tests (fake devices, no hardware)" OFF)

set(XH_IMU_C_STANDARD 23)
set(XH_IMU_CXX_STANDARD 17)

if(NOT XH_IMU_LIB_TYPE MATCHES "^(STATIC|OBJECT)$")
    message(FATAL_ERROR "X-HiBer-Driver-IMU: XH_IMU_LIB_TYPE must be STATIC or OBJECT")
endif()

add_library(xhiber_imu ${XH_IMU_LIB_TYPE}
    ${CMAKE_CURRENT_SOURCE_DIR}/src/module/xh_imu.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/module/xh_imu_bmi088.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/module/xh_imu_ist8310.cpp
)
add_library(XH::imu ALIAS xhiber_imu)

target_include_directories(xhiber_imu PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

set_target_properties(xhiber_imu PROPERTIES
    C_STANDARD ${XH_IMU_C_STANDARD}
    C_STANDARD_REQUIRED ON
    CXX_STANDARD ${XH_IMU_CXX_STANDARD}
    CXX_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE OFF
)

target_compile_definitions(xhiber_imu PUBLIC
    XH_IMU_VERSION_STRING_VALUE="${PROJECT_VERSION}"
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(xhiber_imu PRIVATE -Wall -Wextra)
endif()

# 依赖：xh_def.h（状态码/断言）来自 X-HiBer-OS 的接口头；无 OS 硬依赖
if(TARGET xhiber_os)
    target_link_libraries(xhiber_imu PUBLIC xhiber_os)
endif()

# HAL1 BSP：MCU 工程里存在 stm32cubemx 接口目标时才编入（否则是纯模块库）
if(TARGET stm32cubemx)
    if(XH_IMU_HAL_VERSION STREQUAL "1")
        target_sources(xhiber_imu PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src/bsp/hal1/xh_imu_bsp_hal.cpp
        )
        target_link_libraries(xhiber_imu PRIVATE stm32cubemx)
        message(STATUS "X-HiBer-Driver-IMU: HAL1 BSP enabled")
    else()
        message(STATUS "X-HiBer-Driver-IMU: HAL version ${XH_IMU_HAL_VERSION} (reserved), BSP not built")
    endif()
endif()

# 软件模拟通道（X-HiBer-Driver-SoftwareSPI）：可选依赖，
# 存在 xhiber_sspi 目标时编入适配层，IMU 即可标注 BUS_KIND_SOFTWARE。
if(TARGET xhiber_sspi)
    target_sources(xhiber_imu PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/bsp/sspi/xh_imu_bsp_sspi.cpp
    )
    target_link_libraries(xhiber_imu PUBLIC xhiber_sspi)
    message(STATUS "X-HiBer-Driver-IMU: SoftwareSPI backend enabled")
endif()

# 主机测试：只有显式打开且是主机编译时才有意义
if(XH_IMU_BUILD_TESTS)
    if(CMAKE_CROSSCOMPILING)
        message(WARNING "X-HiBer-Driver-IMU: XH_IMU_BUILD_TESTS is ignored when cross-compiling")
    else()
        enable_testing()
        set(XH_IMU_OS_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../X-HiBer-OS/Interface/include"
            CACHE PATH "X-HiBer-OS interface include dir (for host tests)")
        add_subdirectory(tests)
        message(STATUS "X-HiBer-Driver-IMU: host tests enabled (test_ist8310)")
    endif()
endif()

message(STATUS "X-HiBer-Driver-IMU: type = ${XH_IMU_LIB_TYPE}")
