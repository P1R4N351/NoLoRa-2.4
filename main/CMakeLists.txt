idf_component_register(SRCS "app_main.c" "lora24/lora24_tables.c" "lora24/lora24_phy.c"
                       INCLUDE_DIRS "." "lora24"
                       REQUIRES esp_sdr sdr_os esp_timer heap freertos)

set_source_files_properties(lora24/lora24_tables.c lora24/lora24_phy.c
                            PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(lora24/lora24_phy.c
                            PROPERTIES COMPILE_DEFINITIONS "LORA24_RX_ONLY=1")
