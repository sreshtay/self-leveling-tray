idf_component_register(SRCS "main.c" "platform.c" "VL53L4CD_api.c"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_i2c
                       INCLUDE_DIRS ".")
