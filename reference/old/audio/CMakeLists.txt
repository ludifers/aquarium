idf_component_register(SRCS "src/audio.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES core
                       PRIV_REQUIRES board esp_driver_i2s esp_timer log)
