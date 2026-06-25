# cmake file for DSPBOARD RP2040

if(NOT DEFINED MICROPY_HW_FLASH_STORAGE_BYTES)
    # 将用户文件系统划分为 6MB (6 * 1024 * 1024)
    # 物理 8MB 扣除 6MB 后，固件代码区自动扩容至 2MB，完美容纳中文字库与 LVGL
    set(MICROPY_HW_FLASH_STORAGE_BYTES 6291456)
endif()