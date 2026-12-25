cmake_minimum_required(VERSION 3.20)
project(ET_Robocon_Simulator LANGUAGES CXX)

include(CTest)
option(ET_BUILD_WEBOTS "Build the Webots controller" ON)
option(ET_TEST_WEBOTS "Run a Webots integration test (requires a display)" OFF)
set(WEBOTS_HOME "$ENV{WEBOTS_HOME}" CACHE PATH "Webots installation directory")
set(SPIKE_RT_ROOT "$ENV{SPIKE_RT_ROOT}" CACHE PATH "SPIKE-RT RasPike-ART source tree with submodules")

add_library(drive_core controllers/common/drive.cpp controllers/common/line_trace.cpp)
target_include_directories(drive_core PUBLIC controllers/common)
target_compile_features(drive_core PUBLIC cxx_std_17)
target_compile_options(drive_core PRIVATE -Wall -Wextra -Wpedantic)

if(ET_BUILD_WEBOTS)
    if(NOT SPIKE_RT_ROOT)
        set(SPIKE_RT_ROOT "$ENV{HOME}/etrobo/spike-rt")
    endif()
    set(spike_pybricks "${SPIKE_RT_ROOT}/external/libpybricks/lib")
    if(NOT EXISTS "${SPIKE_RT_ROOT}/drivers/include/spike/pup/motor.h"
        OR NOT EXISTS "${spike_pybricks}/pbio/include/pbio/servo.h")
        message(FATAL_ERROR "Set SPIKE_RT_ROOT to a SPIKE-RT RasPike-ART source tree with its submodules")
    endif()

    if(NOT WEBOTS_HOME)
        find_program(webots_launcher NAMES webots REQUIRED)
        get_filename_component(webots_launcher_real "${webots_launcher}" REALPATH)
        get_filename_component(WEBOTS_HOME "${webots_launcher_real}" DIRECTORY)
        if(NOT EXISTS "${WEBOTS_HOME}/include/controller/c/webots/robot.h")
            find_path(webots_install include/controller/c/webots/robot.h
                PATHS /usr/local/webots /usr/share/webots /opt/webots NO_DEFAULT_PATH REQUIRED)
            set(WEBOTS_HOME "${webots_install}")
        endif()
    endif()

    find_path(webots_cpp_include webots/Supervisor.hpp
        PATHS "${WEBOTS_HOME}/include/controller/cpp" NO_DEFAULT_PATH REQUIRED)
    find_path(webots_c_include webots/robot.h
        PATHS "${WEBOTS_HOME}/include/controller/c" NO_DEFAULT_PATH REQUIRED)
    find_library(webots_cpp_library CppController
        PATHS "${WEBOTS_HOME}/lib/controller" NO_DEFAULT_PATH REQUIRED)
    find_library(webots_c_library Controller
        PATHS "${WEBOTS_HOME}/lib/controller" NO_DEFAULT_PATH REQUIRED)

    add_library(spike_rt_headers INTERFACE)
    target_include_directories(spike_rt_headers SYSTEM INTERFACE
        "${SPIKE_RT_ROOT}/drivers/include" "${SPIKE_RT_ROOT}/drivers"
        "${spike_pybricks}/pbio/include" "${spike_pybricks}/pbio/platform/prime_hub_spike-rt"
        "${spike_pybricks}/lego" "${SPIKE_RT_ROOT}/asp3/include"
        "${SPIKE_RT_ROOT}/asp3/target/dummy_gcc" "${SPIKE_RT_ROOT}/asp3/arch/gcc")

    add_executable(basic_drive
        controllers/basic_drive/main.cpp
        controllers/common/spike_robot.cpp
        compatibility/spike_rt/webots_runtime.cpp)
    target_include_directories(basic_drive PRIVATE compatibility/spike_rt)
    target_include_directories(basic_drive SYSTEM PRIVATE "${webots_cpp_include}" "${webots_c_include}")
    target_link_libraries(basic_drive PRIVATE drive_core spike_rt_headers "${webots_cpp_library}" "${webots_c_library}")
    target_compile_options(basic_drive PRIVATE -Wall -Wextra -Wpedantic)
    set_target_properties(basic_drive PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "$<1:${PROJECT_SOURCE_DIR}/controllers/basic_drive>")
endif()

if(BUILD_TESTING)
    add_executable(drive_test tests/drive_test.cpp)
    target_link_libraries(drive_test PRIVATE drive_core)
    target_compile_options(drive_test PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME drive_unit COMMAND drive_test)
    add_executable(sensor_model_test tests/sensor_model_test.cpp)
    target_compile_features(sensor_model_test PRIVATE cxx_std_17)
    target_include_directories(sensor_model_test PRIVATE compatibility/spike_rt)
    target_compile_options(sensor_model_test PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME sensor_model_unit COMMAND sensor_model_test)

    if(ET_TEST_WEBOTS)
        if(NOT ET_BUILD_WEBOTS)
            message(FATAL_ERROR "ET_TEST_WEBOTS requires ET_BUILD_WEBOTS")
        endif()
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        find_program(webots_for_test NAMES webots PATHS "${WEBOTS_HOME}" NO_DEFAULT_PATH REQUIRED)
        add_test(NAME webots_basic_drive COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/webots_smoke.py" "${webots_for_test}"
            "${PROJECT_SOURCE_DIR}/worlds/validation.wbt")
        add_test(NAME webots_course_2026 COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/webots_smoke.py" "${webots_for_test}"
            "${PROJECT_SOURCE_DIR}/worlds/basic_2026.wbt" --competition)
        add_test(NAME webots_line_trace COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/webots_line_trace.py" "${PROJECT_SOURCE_DIR}/run-simulator.sh"
            "${webots_for_test}")
        add_test(NAME webots_sensor_specifications COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/webots_line_trace.py" "${PROJECT_SOURCE_DIR}/run-simulator.sh"
            "${webots_for_test}" --spec)
        add_test(NAME webots_rehacks_arm COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/webots_rehacks_arm.py" "${webots_for_test}" "${PROJECT_SOURCE_DIR}")
        add_test(NAME webots_automated_trials COMMAND "${Python3_EXECUTABLE}"
            "${PROJECT_SOURCE_DIR}/tests/webots_automated_trials.py"
            "${PROJECT_SOURCE_DIR}/tools/run-trials.py" "${webots_for_test}" "$<TARGET_FILE:basic_drive>")
        set_tests_properties(webots_basic_drive webots_course_2026 PROPERTIES TIMEOUT 120 RUN_SERIAL ON)
        set_tests_properties(webots_line_trace PROPERTIES TIMEOUT 200 RUN_SERIAL ON)
        set_tests_properties(webots_sensor_specifications PROPERTIES TIMEOUT 200 RUN_SERIAL ON)
        set_tests_properties(webots_rehacks_arm PROPERTIES TIMEOUT 100 RUN_SERIAL ON)
        set_tests_properties(webots_automated_trials PROPERTIES TIMEOUT 290 RUN_SERIAL ON)
    endif()
endif()
