# 프로젝트와 빌드 옵션
# C++17을 사용하며 ROS 2 브리지와 Pinocchio 중력 모델 옵션은 기본으로 켜져 있다.
cmake_minimum_required(VERSION 3.22)

project(RAVEN_control VERSION 0.2.0 LANGUAGES CXX)

option(
    RAVEN_BUILD_ROS2_BRIDGE
    "Build the read-only RS02 feedback to ROS 2 joint-state bridge"
    ON
)
option(
    RAVEN_ENABLE_PINOCCHIO_DYNAMICS
    "Build the URDF-backed Pinocchio gravity model"
    ON
)
set(
    RAVEN_URDF_PATH
    "${CMAKE_CURRENT_SOURCE_DIR}/../RAVEN_hardware/urdf/urdf/RAVEN.urdf"
    CACHE FILEPATH
    "RAVEN URDF used by model validation tests"
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 외부 라이브러리 검색
# Linux에서는 yaml-cpp가 필요하고, Pinocchio는 해당 옵션을 켰을 때 필요하다.
find_package(Threads REQUIRED)
find_package(yaml-cpp QUIET)
if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
    find_package(pinocchio CONFIG REQUIRED)
endif()

set(RAVEN_HAS_YAML_CPP 0)
set(RAVEN_YAML_CPP_TARGET "")
if(TARGET yaml-cpp::yaml-cpp)
    set(RAVEN_HAS_YAML_CPP 1)
    set(RAVEN_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
    set(RAVEN_HAS_YAML_CPP 1)
    set(RAVEN_YAML_CPP_TARGET yaml-cpp)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR
        "yaml-cpp is required for RAVEN_control on Linux. "
        "Install libyaml-cpp-dev and configure again.")
else()
    message(WARNING
        "yaml-cpp was not found. Pure configuration validation and "
        "safety tests can build, but loading YAML is unavailable.")
endif()

# 라이브러리와 실행파일에 공통으로 적용하는 컴파일러 경고 옵션.
function(raven_enable_warnings target)
    target_compile_options(
        ${target}
        PRIVATE -Wall -Wextra -Wpedantic
    )
endfunction()

# 공통 정적 라이브러리
# add_library에 STATIC을 지정해 여러 앱이 재사용할 라이브러리를 만든다.
# target_link_libraries는 필요한 라이브러리를 연결한다.
# 예를 들어 raven_gravity_control은 raven_hal을 쓰고, raven_hal은 raven_safety를 쓴다.
add_library(
    raven_safety
    STATIC
    src/safety/joint_limiter.cpp
)
target_include_directories(
    raven_safety
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
raven_enable_warnings(raven_safety)
target_compile_definitions(
    raven_safety
    PRIVATE RAVEN_HAS_YAML_CPP=${RAVEN_HAS_YAML_CPP}
)
if(RAVEN_YAML_CPP_TARGET)
    target_link_libraries(
        raven_safety
        PUBLIC ${RAVEN_YAML_CPP_TARGET}
    )
endif()

add_library(
    raven_hal
    STATIC
    src/config/motor_config.cpp
    src/hal/mit_torque_codec.cpp
    src/hal/motor_driver.cpp
    src/hal/rs02_operation_feedback.cpp
)
target_include_directories(
    raven_hal
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
    raven_hal
    PUBLIC raven_safety Threads::Threads
)
raven_enable_warnings(raven_hal)
target_compile_definitions(
    raven_hal
    PRIVATE RAVEN_HAS_YAML_CPP=${RAVEN_HAS_YAML_CPP}
)

add_library(
    raven_telemetry
    STATIC
    src/telemetry/joint_state_aggregator.cpp
)
target_include_directories(
    raven_telemetry
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(raven_telemetry PUBLIC raven_hal)
raven_enable_warnings(raven_telemetry)

add_library(
    raven_logging
    STATIC
    src/logging/motion_logger.cpp
)
target_include_directories(
    raven_logging
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
raven_enable_warnings(raven_logging)

add_library(
    raven_dynamics
    STATIC
    src/dynamics/gravity_compensator.cpp
)
target_include_directories(
    raven_dynamics
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
raven_enable_warnings(raven_dynamics)

add_library(
    raven_gravity_control
    STATIC
    src/control/gravity_feedforward_controller.cpp
    src/control/gravity_validation_session.cpp
    src/control/mit_command_pipeline.cpp
)
target_include_directories(
    raven_gravity_control
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
    raven_gravity_control
    PUBLIC raven_dynamics raven_hal
)
raven_enable_warnings(raven_gravity_control)

if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
    add_library(
        raven_pinocchio_dynamics
        STATIC
        src/dynamics/pinocchio_gravity_model.cpp
    )
    target_include_directories(
        raven_pinocchio_dynamics
        PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(
        raven_pinocchio_dynamics
        PUBLIC raven_dynamics pinocchio::pinocchio
    )
    raven_enable_warnings(raven_pinocchio_dynamics)
endif()

# 중력 모델 점검 도구
# 이 구간은 Linux 전용 조건 밖에 있다. Pinocchio용 도구는 옵션이 켜졌을 때만 빌드한다.
add_executable(
    gravity_model_check
    tools/gravity_model_check.cpp
)
target_link_libraries(
    gravity_model_check
    PRIVATE raven_dynamics
)
raven_enable_warnings(gravity_model_check)

if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
    add_executable(
        pinocchio_gravity_model_check
        tools/pinocchio_gravity_model_check.cpp
    )
    target_link_libraries(
        pinocchio_gravity_model_check
        PRIVATE raven_pinocchio_dynamics
    )
    raven_enable_warnings(pinocchio_gravity_model_check)
endif()

# 실행 시 읽는 YAML 준비
# CMake 구성 단계에서 빌드 폴더의 config/로 복사한다.
# 로컬 YAML이 있으면 우선 사용하고, 없으면 .example.yaml을 사용한다.
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/config")

function(raven_copy_runtime_config local_name example_name)
    set(local_path "${CMAKE_CURRENT_SOURCE_DIR}/config/${local_name}")
    if(EXISTS "${local_path}")
        set(source_path "${local_path}")
    else()
        set(source_path
            "${CMAKE_CURRENT_SOURCE_DIR}/config/${example_name}")
    endif()
    configure_file(
        "${source_path}"
        "${CMAKE_CURRENT_BINARY_DIR}/config/${local_name}"
        COPYONLY
    )
endfunction()

raven_copy_runtime_config(
    joint_limits.yaml
    joint_limits.example.yaml
)
raven_copy_runtime_config(
    motor_config.yaml
    motor_config.example.yaml
)

# 통합 제어기 P1의 OFF 상태·키보드·정지 처리를 묶는다.
# 실제 SocketCAN 없이 macOS에서도 이 라이브러리를 시험할 수 있다.
add_library(
    raven_off_runtime
    STATIC
    src/input/keyboard_input.cpp
    src/config/raven_main_config.cpp
    src/config/position_setup.cpp
    src/control/float_controller.cpp
    src/control/position_controller.cpp
    src/control/position_ramp.cpp
    src/control/position_wire.cpp
    src/control/joint_trajectory.cpp
    src/safety/path_checker.cpp
    src/sources/motion_source.cpp
    src/safety/stand_guard.cpp
    src/safety/safety_supervisor.cpp
    src/logging/control_log.cpp
    src/runtime/float_mode.cpp
    src/runtime/float_session.cpp
    src/runtime/instance_lock.cpp
    src/runtime/loop_clock.cpp
    src/runtime/mode_manager.cpp
    src/runtime/motor_session.cpp
    src/teach/point_recorder.cpp
    src/teach/clip_storage.cpp
    src/runtime/teach_mode.cpp
    src/runtime/position_motion.cpp
    src/runtime/position_mode.cpp
    src/runtime/position_session.cpp
    src/runtime/robot_state.cpp
    src/runtime/startup.cpp
    src/runtime/status_view.cpp
)
target_link_libraries(raven_off_runtime PUBLIC raven_hal)
raven_enable_warnings(raven_off_runtime)
# FLOAT 구성은 Pinocchio 모델을 선택해 시작 전에 검증한다.
target_compile_definitions(raven_off_runtime PRIVATE
    RAVEN_HAS_YAML_CPP=${RAVEN_HAS_YAML_CPP}
    RAVEN_HAS_PINOCCHIO_DYNAMICS=$<BOOL:${RAVEN_ENABLE_PINOCCHIO_DYNAMICS}>)
if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
    target_link_libraries(raven_off_runtime PUBLIC raven_pinocchio_dynamics)
endif()

# CTest 자동 테스트
# BUILD_TESTING이 켜지면 테스트를 정의한다. add_test는 CTest에서 실행할 명령을 등록한다.
include(CTest)
if(BUILD_TESTING)
    # 모의 CAN 전용 설정 해석기만 simulation 기하를 허용한다.
    get_target_property(RAVEN_RUNTIME_SOURCES raven_off_runtime SOURCES)
    add_library(raven_sim_runtime STATIC ${RAVEN_RUNTIME_SOURCES})
    target_link_libraries(raven_sim_runtime PUBLIC raven_hal)
    target_compile_definitions(raven_sim_runtime PRIVATE RAVEN_ALLOW_SIMULATION_GEOMETRY=1
        RAVEN_HAS_YAML_CPP=${RAVEN_HAS_YAML_CPP}
        RAVEN_HAS_PINOCCHIO_DYNAMICS=$<BOOL:${RAVEN_ENABLE_PINOCCHIO_DYNAMICS}>)
    if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
        target_link_libraries(raven_sim_runtime PUBLIC raven_pinocchio_dynamics)
    endif()
    raven_enable_warnings(raven_sim_runtime)
    # 실기 해석기와 모의 전용 해석기의 simulation 잠금 경계를 각각 확인한다.
    foreach(parser IN ITEMS production simulation)
        add_executable(position_config_${parser}_test tests/position_config_test.cpp)
        if(parser STREQUAL "simulation")
            target_link_libraries(position_config_${parser}_test PRIVATE raven_sim_runtime)
            target_compile_definitions(position_config_${parser}_test PRIVATE RAVEN_EXPECT_SIMULATION=1)
        else()
            target_link_libraries(position_config_${parser}_test PRIVATE raven_off_runtime)
            target_compile_definitions(position_config_${parser}_test PRIVATE RAVEN_EXPECT_SIMULATION=0)
        endif()
        raven_enable_warnings(position_config_${parser}_test)
        add_test(NAME position_config_${parser}_test COMMAND position_config_${parser}_test)
    endforeach()
    # 마지막 0명령·Restore 복구·새 확인·재진입의 경계 조합을 검사한다.
    add_executable(p3_safety_edges_test tests/p3_safety_edges_test.cpp)
    target_link_libraries(p3_safety_edges_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p3_safety_edges_test)
    add_test(NAME p3_safety_edges_test COMMAND p3_safety_edges_test)
    # 명세의 관성·중력·스케일 18조합으로 접촉과 받침 검사를 검증한다.
    add_executable(p3_physics_test tests/p3_physics_test.cpp)
    target_link_libraries(p3_physics_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p3_physics_test)
    add_test(NAME p3_physics_test COMMAND p3_physics_test)
    # 녹화 표본·저장 원자성·실패 주입과 공용 재생 경로를 검사한다.
    add_executable(p4_teach_test tests/p4_teach_test.cpp)
    target_link_libraries(p4_teach_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p4_teach_test)
    add_test(NAME p4_teach_test COMMAND p4_teach_test)
    # 공용 경로 검사와 실제 모의 CAN의 이동·제동·자동 홈을 검증한다.
    add_executable(p3_motion_test tests/p3_motion_test.cpp)
    target_link_libraries(p3_motion_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p3_motion_test)
    add_test(NAME p3_motion_test COMMAND p3_motion_test)
    # POSITION 인수인계의 열 가지 실행 오류를 모의 CAN으로 재현한다.
    add_executable(p3_session_test tests/p3_session_test.cpp)
    target_link_libraries(p3_session_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p3_session_test)
    add_test(NAME p3_session_test COMMAND p3_session_test)
    # POSITION의 게인, 목표 오차와 구동 토크 제한을 검사한다.
    add_executable(position_controller_test tests/position_controller_test.cpp)
    target_link_libraries(position_controller_test PRIVATE raven_off_runtime)
    raven_enable_warnings(position_controller_test)
    add_test(NAME position_controller_test COMMAND position_controller_test)

    # 받침대 거리와 표본 사이의 경로 보장을 모의 기하로 확인한다.
    add_executable(stand_guard_test tests/stand_guard_test.cpp)
    target_link_libraries(stand_guard_test PRIVATE raven_off_runtime)
    target_compile_definitions(stand_guard_test PRIVATE
        RAVEN_TEST_PINOCCHIO=$<BOOL:${RAVEN_ENABLE_PINOCCHIO_DYNAMICS}>)
    raven_enable_warnings(stand_guard_test)
    add_test(NAME stand_guard_test COMMAND stand_guard_test "${RAVEN_URDF_PATH}")

    # P1은 모의 CAN으로 OFF 전환·정지와 입력을 검증한다.
    add_executable(p1_off_runtime_test tests/p1_off_runtime_test.cpp)
    target_link_libraries(p1_off_runtime_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p1_off_runtime_test)
    add_test(NAME p1_off_runtime_test COMMAND p1_off_runtime_test)

    # 모의 CAN과 가짜 시간으로 FLOAT 전환·한계·정지를 검증한다.
    add_executable(p2_float_test tests/p2_float_test.cpp)
    target_link_libraries(p2_float_test PRIVATE raven_off_runtime)
    raven_enable_warnings(p2_float_test)
    add_test(NAME p2_float_test COMMAND p2_float_test)
    set_tests_properties(p2_float_test PROPERTIES ENVIRONMENT
        "RAVEN_FLOAT_EXAMPLE=${CMAKE_CURRENT_SOURCE_DIR}/config/raven_main.example.yaml")

    if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
        set_property(TEST p2_float_test APPEND PROPERTY ENVIRONMENT
            "RAVEN_P2_TEST_URDF=${RAVEN_URDF_PATH}")
    endif()

    # 같은 main을 모의 장치에 연결해 실제 터미널과 시그널을 시험한다.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    # P2 구조 분리 전후 모의 CAN·상태·안내가 같은지 비교한다.
    if(Python3_Interpreter_FOUND)
        add_test(NAME p2_structure_equivalence_test COMMAND
            "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/p2_trace_compare.py"
            $<TARGET_FILE:p2_float_test>)
        set_tests_properties(p2_structure_equivalence_test PROPERTIES TIMEOUT 30)
        # POSITION을 푼 정책에서도 FLOAT의 실제 바이트·전환이 같은지 확인한다.
        add_test(NAME p34_policy_equivalence_test COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/p34_trace_compare.py" $<TARGET_FILE:p2_float_test>)
        set_tests_properties(p34_policy_equivalence_test PROPERTIES TIMEOUT 30 ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1")
    endif()
    if(Python3_Interpreter_FOUND AND RAVEN_HAS_YAML_CPP)
        # 실기와 같은 main 조립을 POSITION·Teach 전용 모의 CAN과 PTY에서 검사한다.
        add_executable(p34_cli_test_app apps/main.cpp tests/p34_mock_can_interface.cpp)
        target_link_libraries(p34_cli_test_app PRIVATE raven_sim_runtime)
        raven_enable_warnings(p34_cli_test_app)
        add_test(NAME p34_cli_test COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/p34_cli_test.py" $<TARGET_FILE:p34_cli_test_app>
            "${CMAKE_CURRENT_SOURCE_DIR}/config/joint_limits.example.yaml"
            "${CMAKE_CURRENT_SOURCE_DIR}/config/motor_config.example.yaml")
        set_tests_properties(p34_cli_test PROPERTIES TIMEOUT 100 ENVIRONMENT
            "PYTHONDONTWRITEBYTECODE=1;RAVEN_P34_PINOCCHIO=$<BOOL:${RAVEN_ENABLE_PINOCCHIO_DYNAMICS}>;RAVEN_P34_URDF=${RAVEN_URDF_PATH};RAVEN_P34_DEMO=${CMAKE_CURRENT_SOURCE_DIR}/config/demos/exhibit_showcase.yaml")
        add_executable(p1_cli_test_app apps/main.cpp tests/p1_mock_can_interface.cpp)
        target_link_libraries(p1_cli_test_app PRIVATE raven_off_runtime)
        raven_enable_warnings(p1_cli_test_app)
        add_test(
            NAME p1_cli_test
            COMMAND
                "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/p1_cli_test.py"
                $<TARGET_FILE:p1_cli_test_app>
                "${CMAKE_CURRENT_SOURCE_DIR}/config/joint_limits.example.yaml"
                "${CMAKE_CURRENT_SOURCE_DIR}/config/motor_config.example.yaml"
        )
        set_tests_properties(p1_cli_test PROPERTIES TIMEOUT 30)
        # 실제 main의 FLOAT 확인·켜기·안전 종료를 모의 CAN으로 시험한다.
        add_test(NAME p2_cli_test COMMAND
            "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/p1_cli_test.py"
            $<TARGET_FILE:p1_cli_test_app>
            "${CMAKE_CURRENT_SOURCE_DIR}/config/joint_limits.example.yaml"
            "${CMAKE_CURRENT_SOURCE_DIR}/config/motor_config.example.yaml")
        set_tests_properties(p2_cli_test PROPERTIES TIMEOUT 30 ENVIRONMENT
            "RAVEN_RUN_P2_ONLY=1;RAVEN_P2_PINOCCHIO=$<BOOL:${RAVEN_ENABLE_PINOCCHIO_DYNAMICS}>;RAVEN_P2_EXAMPLE=${CMAKE_CURRENT_SOURCE_DIR}/config/raven_main.example.yaml;RAVEN_P2_URDF=${RAVEN_URDF_PATH}")
    endif()

    add_executable(
        joint_limiter_test
        tests/joint_limiter_test.cpp
    )
    target_link_libraries(joint_limiter_test PRIVATE raven_safety)
    raven_enable_warnings(joint_limiter_test)
    add_test(NAME joint_limiter_test COMMAND joint_limiter_test)

    add_executable(
        motor_driver_safety_test
        tests/motor_driver_safety_test.cpp
    )
    target_link_libraries(motor_driver_safety_test PRIVATE raven_hal)
    raven_enable_warnings(motor_driver_safety_test)
    add_test(
        NAME motor_driver_safety_test
        COMMAND motor_driver_safety_test
    )

    add_executable(
        mit_torque_codec_test
        tests/mit_torque_codec_test.cpp
    )
    target_link_libraries(mit_torque_codec_test PRIVATE raven_hal)
    raven_enable_warnings(mit_torque_codec_test)
    add_test(NAME mit_torque_codec_test COMMAND mit_torque_codec_test)

    add_executable(
        motor_config_test
        tests/motor_config_test.cpp
    )
    target_link_libraries(motor_config_test PRIVATE raven_hal)
    target_compile_definitions(
        motor_config_test
        PRIVATE RAVEN_HAS_YAML_CPP=${RAVEN_HAS_YAML_CPP}
    )
    raven_enable_warnings(motor_config_test)
    add_test(
        NAME motor_config_test
        COMMAND
            motor_config_test
            "${CMAKE_CURRENT_SOURCE_DIR}/config/motor_config.example.yaml"
    )

    add_executable(
        motion_logger_test
        tests/motion_logger_test.cpp
    )
    target_link_libraries(motion_logger_test PRIVATE raven_logging)
    raven_enable_warnings(motion_logger_test)
    add_test(NAME motion_logger_test COMMAND motion_logger_test)

    add_executable(
        gravity_compensator_test
        tests/gravity_compensator_test.cpp
    )
    target_link_libraries(
        gravity_compensator_test
        PRIVATE raven_dynamics
    )
    raven_enable_warnings(gravity_compensator_test)
    add_test(
        NAME gravity_compensator_test
        COMMAND gravity_compensator_test
    )

    add_executable(
        gravity_feedforward_controller_test
        tests/gravity_feedforward_controller_test.cpp
    )
    target_link_libraries(
        gravity_feedforward_controller_test
        PRIVATE raven_gravity_control
    )
    raven_enable_warnings(gravity_feedforward_controller_test)
    add_test(
        NAME gravity_feedforward_controller_test
        COMMAND gravity_feedforward_controller_test
    )

    add_executable(
        gravity_validation_session_test
        tests/gravity_validation_session_test.cpp
    )
    target_link_libraries(
        gravity_validation_session_test
        PRIVATE raven_gravity_control
    )
    raven_enable_warnings(gravity_validation_session_test)
    add_test(
        NAME gravity_validation_session_test
        COMMAND gravity_validation_session_test
    )

    add_executable(
        mit_command_pipeline_test
        tests/mit_command_pipeline_test.cpp
    )
    target_link_libraries(
        mit_command_pipeline_test
        PRIVATE raven_gravity_control
    )
    raven_enable_warnings(mit_command_pipeline_test)
    add_test(
        NAME mit_command_pipeline_test
        COMMAND mit_command_pipeline_test
    )

    # Python이 있으면 기존 스크립트를 테스트로 등록해 별도 실행파일 없이 실행한다.
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(
            NAME analyze_characterization_test
            COMMAND
                "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/tests/analyze_characterization_test.py"
                "${CMAKE_CURRENT_SOURCE_DIR}/tools/analyze_characterization.py"
        )
    endif()

    if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
        if(NOT EXISTS "${RAVEN_URDF_PATH}")
            message(FATAL_ERROR
                "RAVEN_URDF_PATH does not exist: ${RAVEN_URDF_PATH}")
        endif()
        add_executable(
            pinocchio_gravity_model_test
            tests/pinocchio_gravity_model_test.cpp
        )
        target_link_libraries(
            pinocchio_gravity_model_test
            PRIVATE raven_pinocchio_dynamics
        )
        raven_enable_warnings(pinocchio_gravity_model_test)
        add_test(
            NAME pinocchio_gravity_model_test
            COMMAND pinocchio_gravity_model_test "${RAVEN_URDF_PATH}"
        )
    endif()

    add_executable(
        joint_state_aggregator_test
        tests/joint_state_aggregator_test.cpp
    )
    target_link_libraries(
        joint_state_aggregator_test
        PRIVATE raven_telemetry
    )
    raven_enable_warnings(joint_state_aggregator_test)
    add_test(
        NAME joint_state_aggregator_test
        COMMAND joint_state_aggregator_test
    )
endif()

# Linux 전용 빌드
# SocketCAN 구현을 앞에서 선언한 raven_hal에 추가한다.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(raven_hal PRIVATE src/hal/can_interface.cpp)

    # 실제 SocketCAN을 사용하는 OFF 전용 통합 제어기. Pinocchio 없이도 빌드한다.
    # P2부터 조건을 확인한 뒤 FLOAT을 열고, Pinocchio 없이 빌드한 경우 OFF만 제공한다.
    add_executable(raven_main apps/main.cpp)
    target_link_libraries(raven_main PRIVATE raven_off_runtime)
    raven_enable_warnings(raven_main)

    # ROS 2 브리지는 옵션과 필요한 패키지가 있으면 앱 실행파일 1개를 추가한다.
    # Pinocchio 옵션과는 독립이다.
    if(RAVEN_BUILD_ROS2_BRIDGE)
        find_package(ament_cmake QUIET)
        find_package(rclcpp QUIET)
        find_package(sensor_msgs QUIET)
        if(ament_cmake_FOUND AND rclcpp_FOUND AND sensor_msgs_FOUND)
            add_executable(
                raven_joint_state_bridge
                apps/ros2/joint_state_bridge.cpp
            )
            target_link_libraries(
                raven_joint_state_bridge
                raven_telemetry
                raven_hal
            )
            ament_target_dependencies(
                raven_joint_state_bridge
                rclcpp
                sensor_msgs
            )
            raven_enable_warnings(raven_joint_state_bridge)
        else()
            message(WARNING
                "ROS 2 was not found in the current environment. "
                "raven_joint_state_bridge will not be built. "
                "Source /opt/ros/<distro>/setup.bash and configure again.")
        endif()
    endif()

    # 이 함수도 add executable을 호출해 지정한 이름의 실행파일을 정의한다.
    function(raven_add_linux_executable target source)
        add_executable(${target} ${source})
        target_link_libraries(${target} PRIVATE Threads::Threads)
        raven_enable_warnings(${target})
    endfunction()

    raven_add_linux_executable(
        motor_id_config
        tools/motor_id_config.cpp
    )

    # Pinocchio를 사용하는 Linux 앱과 게인 조정 도구.
    if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
        add_executable(
            motor_gain_tuner
            tools/motor_gain_tuner.cpp
        )
        target_link_libraries(
            motor_gain_tuner
            PRIVATE
                raven_hal
                raven_gravity_control
                raven_pinocchio_dynamics
        )
        raven_enable_warnings(motor_gain_tuner)

        # apps/debug/는 디버그 실행파일 1개를 만든다.
        # 바로 뒤의 apps/ 최상위 .cpp 4개도 각각 별도 실행파일로 빌드한다.
        add_executable(
            position_control_multi
            apps/debug/position_control_multi.cpp
        )
        target_link_libraries(
            position_control_multi
            PRIVATE
                raven_hal
                raven_gravity_control
                raven_pinocchio_dynamics
        )
        raven_enable_warnings(position_control_multi)
        add_executable(
            coordinated_motion_demo
            apps/coordinated_motion_demo.cpp
        )
        target_link_libraries(
            coordinated_motion_demo
            PRIVATE
                raven_hal
                raven_logging
                raven_gravity_control
                raven_pinocchio_dynamics
        )
        raven_enable_warnings(coordinated_motion_demo)

        add_executable(
            scripted_motion_demo
            apps/scripted_motion_demo.cpp
        )
        target_link_libraries(
            scripted_motion_demo
            PRIVATE
                raven_hal
                raven_logging
                raven_gravity_control
                raven_pinocchio_dynamics
                ${RAVEN_YAML_CPP_TARGET}
        )
        raven_enable_warnings(scripted_motion_demo)

        add_executable(
            teach_and_play_demo
            apps/teach_and_play_demo.cpp
        )
        target_link_libraries(
            teach_and_play_demo
            PRIVATE
                raven_hal
                raven_logging
                raven_gravity_control
                raven_pinocchio_dynamics
        )
        raven_enable_warnings(teach_and_play_demo)

        add_executable(
            gravity_feedforward_validation
            apps/gravity_feedforward_validation.cpp
        )
        target_link_libraries(
            gravity_feedforward_validation
            PRIVATE
                raven_hal
                raven_logging
                raven_gravity_control
                raven_pinocchio_dynamics
        )
        raven_enable_warnings(gravity_feedforward_validation)
    else()
        message(WARNING
            "Pinocchio dynamics are disabled. Gravity-integrated motion "
            "demos will not be built.")
    endif()

    # 관절 특성 측정 도구는 BUILD_TESTING과 별개로 Linux에서 빌드한다.
    # Pinocchio가 켜져 있으면 중력 모델 라이브러리도 연결한다.
    add_executable(
        joint_characterization
        tests/hardware/joint_characterization.cpp
    )
    target_link_libraries(
        joint_characterization
        PRIVATE
            raven_hal
            raven_logging
            raven_dynamics
            ${RAVEN_YAML_CPP_TARGET}
    )
    if(RAVEN_ENABLE_PINOCCHIO_DYNAMICS)
        target_link_libraries(
            joint_characterization
            PRIVATE raven_pinocchio_dynamics
        )
        target_compile_definitions(
            joint_characterization
            PRIVATE RAVEN_HAS_PINOCCHIO_DYNAMICS=1
        )
    else()
        target_compile_definitions(
            joint_characterization
            PRIVATE RAVEN_HAS_PINOCCHIO_DYNAMICS=0
        )
    endif()
    raven_enable_warnings(joint_characterization)

    raven_add_linux_executable(
        show_xbox_control_data
        tools/show_xbox_control_data.cpp
    )
else()
    message(STATUS
        "Linux SocketCAN executables are skipped on "
        "${CMAKE_SYSTEM_NAME}.")
endif()
