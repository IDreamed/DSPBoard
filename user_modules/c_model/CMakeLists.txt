# user_modules/c_model/CMakeLists.txt

# 1. 定义一个完全符合官方规范的 INTERFACE 库
add_library(usermod_c_model INTERFACE)

# 2. 绑定你的核心 C 驱动源码
target_sources(usermod_c_model INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/st7789_c.c
)

# 【核心解法：直接对当前子模块强行喂入物理路径，避开 Target 绑定】
target_include_directories(usermod_c_model INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/..
    /Users/zhangguangzhao/micropython/user_modules
    /Users/zhangguangzhao/micropython/user_modules/lv_binding_micropython
    /Users/zhangguangzhao/micropython/user_modules/lv_binding_micropython/lvgl
    ${MICROPY_DIR}/ports/rp2
)

# 3. 链接 Pico SDK 底层硬件驱动（SDK 允许直接链接，因为它是全局全局静态库）
target_link_libraries(usermod_c_model INTERFACE
    hardware_dma
    hardware_spi
    hardware_gpio
)

# 4. 把你完备的子模块挂载到全局外部模块主链 usermod 上
target_link_libraries(usermod INTERFACE usermod_c_model)