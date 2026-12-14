set(requires driver esp_lcd screen esp_timer)

if("${IDF_VERSION_MAJOR}" VERSION_GREATER_EQUAL "6")
    list(APPEND requires esp_driver_gpio esp_driver_dma)
endif()

if("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_GREATER_EQUAL "5.0")
    list(APPEND requires esp_psram esp_timer qmsd_utils)
endif()

set(src_dirs lcd_panel)

if (CONFIG_IDF_TARGET_ESP32S3)
    list(APPEND src_dirs rgb_panel)
    if (CONFIG_QMSD_RGB_PANEL_PHASE_TELEMETRY)
        set(phase_dir src)
        set_source_files_properties("src/qmsd_rgb_phase.c" PROPERTIES COMPILE_OPTIONS "-Werror=switch;-Werror=switch-enum")
    endif()
endif()

idf_component_register(
    SRC_DIRS ${src_dirs} ${phase_dir}
    EXCLUDE_SRCS "src/qmsd_rgb_phase.proof.c"
    PRIV_INCLUDE_DIRS src
    INCLUDE_DIRS ${src_dirs}
    REQUIRES ${requires} 
)
