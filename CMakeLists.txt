cmake_minimum_required(VERSION 3.16)

project(Task_final LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenCV REQUIRED COMPONENTS
    core
    imgproc
    calib3d
)

find_package(Eigen3 REQUIRED)
# LibXR
set(LIBXR_SYSTEM linux)
set(LIBXR_DRIVER linux)

add_subdirectory(third_party/libxr)

# TinyMPC
add_subdirectory(third_party/tinympc EXCLUDE_FROM_ALL)

add_library(detector STATIC
    src/detector/armor_detector.cpp
    src/detector/armor_detector.hpp
)

target_include_directories(detector PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/detector
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(detector PUBLIC
    ${OpenCV_LIBS}
)
add_library(pnp_solver STATIC
    src/solver/pnp_solver.cpp
    src/solver/bevy_pose.cpp
    src/solver/pnp_solver.hpp
)

target_include_directories(pnp_solver PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/solver
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(pnp_solver PUBLIC
    opencv_core
    opencv_calib3d
    Eigen3::Eigen
)

add_library(robot_pose_estimator STATIC
    src/tracker/robot_pose_estimator.cpp
    src/tracker/robot_pose_estimator.hpp
)

target_include_directories(robot_pose_estimator PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/tracker
)

target_link_libraries(robot_pose_estimator PUBLIC
    Eigen3::Eigen
)

# MPC
add_library(gimbal_mpc STATIC
    src/controller/gimbal_mpc.cpp
    src/controller/gimbal_mpc.hpp
)

target_include_directories(gimbal_mpc PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/controller
)

target_link_libraries(gimbal_mpc
    PUBLIC
        Eigen3::Eigen
    PRIVATE
        tinympcstatic
)
target_sources(gimbal_mpc PRIVATE
    src/controller/gimbal_estimator.cpp
    src/controller/gimbal_estimator.hpp
    src/controller/gimbal_controller.cpp
    src/controller/gimbal_controller.hpp
)
# 统一 TinyMPC 和 Gimbal MPC 使用的 Eigen 版本
foreach(t IN ITEMS tinympcstatic gimbal_mpc)
    set_property(
        TARGET ${t}
        PROPERTY NO_SYSTEM_FROM_IMPORTED ON
    )

    target_include_directories(${t} BEFORE PRIVATE
        "$<TARGET_PROPERTY:Eigen3::Eigen,INTERFACE_INCLUDE_DIRECTORIES>"
    )
endforeach()

add_library(planner STATIC
    src/ballistics/trajectory.cpp
    src/planner/planner.cpp
)
target_include_directories(planner PUBLIC src/planner src/ballistics)
target_link_libraries(planner PUBLIC robot_pose_estimator)

# Main executable
add_executable(autoaim
    src/main.cpp
)

target_link_libraries(autoaim PRIVATE
    xr
    detector
    pnp_solver
    robot_pose_estimator
    gimbal_mpc
    planner
)
set_property(TARGET autoaim
    PROPERTY NO_SYSTEM_FROM_IMPORTED ON
)

target_include_directories(autoaim BEFORE PRIVATE
    "$<TARGET_PROPERTY:Eigen3::Eigen,INTERFACE_INCLUDE_DIRECTORIES>"
)
