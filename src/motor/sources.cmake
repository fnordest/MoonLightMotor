# Include before idf_component_register; append MM_MOTOR_SOURCES to SRCS.
set(MM_MOTOR_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/../core/services/MotorService.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../core/services/MotionPlanner.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../platform/esp32/platform_esp32_motor.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../platform/esp32/platform_esp32_rmtmotor.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../platform/esp32/platform_esp32_mcpwm.cpp"
)
set(MM_MOTOR_REQUIRES esp_driver_gpio esp_driver_rmt esp_driver_mcpwm esp_driver_pcnt esp_timer esp_hw_support)
