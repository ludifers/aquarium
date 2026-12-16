idf_component_register(SRCS "src/display.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_lcd esp_driver_spi esp_driver_gpio
                       PRIV_REQUIRES board esp_driver_ledc)
