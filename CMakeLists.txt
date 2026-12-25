cmake_minimum_required(VERSION 3.20)
project(ET_Robocon_Simulator LANGUAGES CXX)

include(CTest)
option(ET_BUILD_WEBOTS "Build the Webots controller" ON)
option(ET_TEST_WEBOTS "Run a Webots integration test (requires a display)" OFF)
set(WEBOTS_HOME "$ENV{WEBOTS_HOME}" CACHE PATH "Webots installation directory")

add_library(drive_core controllers/common/drive.cpp controllers/common/line_trace.cpp)
target_include_directories(drive_core PUBLIC controllers/common)
target_compile_features(drive_core PUBLIC cxx_std_17)
target_compile_options(drive_core PRIVATE -Wall -Wextra -Wpedantic)

if(ET_BUILD_WEBOTS)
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

    add_executable(basic_drive controllers/basic_drive/main.cpp)
    target_include_directories(basic_drive SYSTEM PRIVATE "${webots_cpp_include}" "${webots_c_include}")
    target_link_libraries(basic_drive PRIVATE drive_core "${webots_cpp_library}" "${webots_c_library}")
    target_compile_options(basic_drive PRIVATE -Wall -Wextra -Wpedantic)
    set_target_properties(basic_drive PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "$<1:${PROJECT_SOURCE_DIR}/controllers/basic_drive>")
endif()

if(BUILD_TESTING)
    add_executable(drive_test tests/drive_test.cpp)
    target_link_libraries(drive_test PRIVATE drive_core)
    target_compile_options(drive_test PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME drive_unit COMMAND drive_test)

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
        set_tests_properties(webots_basic_drive webots_course_2026 PROPERTIES TIMEOUT 120 RUN_SERIAL ON)
        set_tests_properties(webots_line_trace PROPERTIES TIMEOUT 200 RUN_SERIAL ON)
    endif()
endif()
