idf_component_register(SRCS "src/veml7700.cpp" "src/light_monitor.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2c
                       PRIV_REQUIRES board core log)
