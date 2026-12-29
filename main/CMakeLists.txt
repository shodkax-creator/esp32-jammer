set(deps esp_sdr sdr_os esp_driver_gpio esp_timer)
if(DEFINED ENV{M5_LIBS})
  list(APPEND deps M5Unified)
endif()
idf_component_register(SRCS "main.cpp" REQUIRES ${deps}
                       PRIV_INCLUDE_DIRS "../../upstream/esp-sdr/main/common")
target_compile_options(${COMPONENT_LIB} PRIVATE -O3)
