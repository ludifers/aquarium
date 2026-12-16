idf_component_register(SRCS "src/motion.cpp" "src/fake_imu.cpp" "src/lsm6ds3.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_i2c
                       PRIV_REQUIRES board core esp_timer log)
