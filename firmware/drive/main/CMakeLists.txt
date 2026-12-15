idf_component_register(SRCS "main.c" "can_heartbeat.c" "phone_control.c" "motion.c" "kobuki_feedback.c" "square.c" INCLUDE_DIRS ".")
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-cpp)
