cmake_minimum_required(VERSION 3.16)
project(gripper_linux_cpp LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "gripper_linux_cpp requires Linux")
endif()

add_library(gripper_linux_cpp STATIC src/gripper.cpp)
target_compile_features(gripper_linux_cpp PUBLIC cxx_std_17)
target_include_directories(gripper_linux_cpp PUBLIC include)
