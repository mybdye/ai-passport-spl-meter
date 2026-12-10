idf_component_register(
    SRCS "main.c"
         "app_spl.c"
         "spl_dsp.c"
         "spl_meter.c"
     INCLUDE_DIRS "."
    REQUIRES bsp esp_timer nvs_flash
)