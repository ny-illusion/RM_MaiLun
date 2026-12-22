# 在 newchassis 根目录单独构建 PC 测试，不参与单片机固件编译。
# cmake -S tests -B build/host -G Ninja
# cmake --build build/host
# ctest --test-dir build/host --output-on-failure
cmake_minimum_required(VERSION 3.22)
project(chassis_host_tests LANGUAGES C CXX)
enable_testing()
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror -UNDEBUG)
set(src ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Src)
set(gimbal ${CMAKE_CURRENT_SOURCE_DIR}/../../Gimbal/Core)

function(chassis_test name)
    add_executable(${name} test_${name}.cpp ${ARGN})
    target_include_directories(${name} PRIVATE mocks/imu mocks ../Core/Inc)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

chassis_test(dbus_input ${src}/dbus_unpack.cpp ${src}/dbus_provider.cpp)
target_compile_definitions(dbus_input PRIVATE DBUS_UNPACK_HOST_TEST)
chassis_test(chassis_mix ${src}/chassis_mix.cpp)
chassis_test(chassis_motor ${src}/chassis_motor.cpp ${src}/motor_can.cpp ${src}/can_bus.cpp)
chassis_test(imu ${src}/app_entry.cpp ${src}/imu_bmi088.cpp ${src}/gyro_feedback.cpp ${src}/gyro_can.cpp)

set(control_sources
    ${src}/chassis_task.cpp ${src}/dbus_unpack.cpp ${src}/dbus_provider.cpp
    ${src}/can_bus.cpp ${src}/gimbal_feedback.cpp ${src}/gyro_feedback.cpp
    ${src}/gyro_can.cpp ${src}/chassis_ctrl.cpp ${src}/chassis_mix.cpp
    ${src}/chassis_motor.cpp ${src}/motor_can.cpp)
chassis_test(chassis_task ${control_sources})

if(EXISTS "${gimbal}/Src/gimbal_can_bus.c")
    add_library(original_gimbal STATIC mocks/gimbal/peer.c
        ${gimbal}/Src/gimbal_can_bus.c ${gimbal}/Src/gimbal_remote_input.c
        ${gimbal}/Src/gimbal_yaw_control.c ${gimbal}/Src/motor2006.c)
    target_include_directories(original_gimbal PRIVATE mocks/gimbal ${gimbal}/Inc)
    chassis_test(gimbal_link ${control_sources})
    target_link_libraries(gimbal_link PRIVATE original_gimbal)
else()
    message(WARNING "Missing ../Gimbal, skipping the two-board CAN test")
endif()
