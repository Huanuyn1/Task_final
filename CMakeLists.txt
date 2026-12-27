cmake_minimum_required(VERSION 3.16)

project(Task_final LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# LibXR
set(LIBXR_SYSTEM linux)
set(LIBXR_DRIVER linux)

add_subdirectory(third_party/libxr)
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
