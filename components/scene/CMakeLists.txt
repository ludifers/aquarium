idf_component_register(SRCS "src/aquarium.cpp" "src/gravity_tank.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES gfx
                       PRIV_REQUIRES esp_timer log)
# The particle solver is the hottest code in the app (core 0): relaxed float
# semantics let the compiler skip errno/NaN handling and fuse multiply-adds.
set_source_files_properties(src/gravity_tank.cpp PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")
