# IST8310 驱动主机测试（假 I2C 器件，不依赖硬件）
#
# 仅在主机（非交叉编译）且 XH_IMU_BUILD_TESTS=ON 时参与构建：
#   cmake -DXH_IMU_BUILD_TESTS=ON ...
#   cmake --build . --target test_ist8310 && ctest -R ist8310
add_executable(test_ist8310
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ist8310.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/module/xh_imu.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/module/xh_imu_bmi088.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/module/xh_imu_ist8310.cpp
)

target_include_directories(test_ist8310 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    $<BUILD_INTERFACE:${XH_IMU_OS_INCLUDE_DIR}>
)

set_target_properties(test_ist8310 PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

add_test(NAME ist8310 COMMAND test_ist8310)
