# user_modules/micropython.cmake
cmake_minimum_required(VERSION 3.12)

# 1. 正常引入 LVGL 的编译脚本
include(${CMAKE_CURRENT_LIST_DIR}/lv_binding_micropython/bindings.cmake)

# 2. 正常引入你的硬件驱动 C 模块
include(${CMAKE_CURRENT_LIST_DIR}/c_model/CMakeLists.txt)