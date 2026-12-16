# Virtual Aquarium — ESP32-S3 desktop companion
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only build components that main (transitively) depends on.
idf_build_set_property(MINIMAL_BUILD ON)
project(aquarium)
