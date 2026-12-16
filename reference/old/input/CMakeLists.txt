idf_component_register(SRCS "src/button_input.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio
                       PRIV_REQUIRES board core esp_timer)
