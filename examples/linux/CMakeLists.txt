cmake_minimum_required(VERSION 3.16)
project(gripper_example LANGUAGES CXX)

set(THREADS_PREFER_PTHREAD_FLAG TRUE)
find_package(Threads REQUIRED)
add_subdirectory(../../Gripper-SDK/linux-cpp gripper-linux)
add_executable(gripper_example main.cpp)
target_link_libraries(gripper_example PRIVATE gripper_damiao_usb2can Threads::Threads)
target_compile_options(gripper_example PRIVATE -Wall -Wextra -Wpedantic)
