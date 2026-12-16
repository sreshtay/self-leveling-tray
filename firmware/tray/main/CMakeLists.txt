idf_component_register(SRCS "main.c" "imu.c" "level.c" INCLUDE_DIRS ".")
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-cpp)