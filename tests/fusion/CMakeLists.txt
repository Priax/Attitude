cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(test_fusion)

target_sources(app PRIVATE src/test_fusion.c ../../src/fusion.c ../../src/quat.c)
target_include_directories(app PRIVATE ../../src)

set_source_files_properties(src/test_fusion.c PROPERTIES COMPILE_OPTIONS -Wno-double-promotion)
set_source_files_properties(../../src/fusion.c ../../src/quat.c PROPERTIES COMPILE_OPTIONS -Wmissing-prototypes)
