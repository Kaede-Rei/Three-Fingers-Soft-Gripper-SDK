cmake_minimum_required(VERSION 3.16)
project(gripper_linux_cpp LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "gripper_linux_cpp requires Linux")
endif()

add_library(gripper_linux_cpp STATIC src/gripper.cpp)
target_compile_features(gripper_linux_cpp PUBLIC cxx_std_17)
target_include_directories(gripper_linux_cpp PUBLIC include)

set(THREADS_PREFER_PTHREAD_FLAG TRUE)
find_package(Threads REQUIRED)
add_library(gripper_damiao_usb2can STATIC src/transport/damiao_usb2can.cpp)
target_link_libraries(gripper_damiao_usb2can PUBLIC gripper_linux_cpp PRIVATE Threads::Threads)
