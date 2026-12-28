set(controller_SRC KinovaPositionSSMPFLController.cpp)
set(controller_HDR KinovaPositionSSMPFLController.h api.h)

add_library(${PROJECT_NAME} SHARED ${controller_SRC} ${controller_HDR})
if(WITH_SMPLH_CONTACT_LOGGING)
  target_compile_definitions(${PROJECT_NAME} PUBLIC WITH_SMPLH_CONTACT_LOGGING)
  target_include_directories(${PROJECT_NAME} PRIVATE ${SMPLH_CONTACT_INCLUDE_DIR})
endif()
if(WITH_SMPLH_CONTACT_LOGGING OR WITH_BOTA_HARDWARE)
  target_compile_definitions(${PROJECT_NAME} PUBLIC WITH_SENSOR_IMPACT)
endif()
if(WITH_BOTA_HARDWARE)
  target_compile_definitions(${PROJECT_NAME} PUBLIC WITH_BOTA_HARDWARE)
  add_plugin(BotaForceSensor BotaForceSensor.cpp BotaSample.h)
  target_link_libraries(BotaForceSensor PRIVATE rclcpp::rclcpp Threads::Threads
    ${bota_driver_TARGETS})
endif()
target_link_libraries(${PROJECT_NAME} PUBLIC mc_rtc::mc_control_fsm human_robot_distance_api::human_robot_distance_api)
set_target_properties(${PROJECT_NAME} PROPERTIES
  COMPILE_FLAGS "-DKinovaPositionSSMPFLController_EXPORTS")
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION "${MC_RTC_LIBDIR}"
  LIBRARY DESTINATION "${MC_RTC_LIBDIR}"
  RUNTIME DESTINATION bin)

add_controller(${PROJECT_NAME}_controller lib.cpp)
target_link_libraries(${PROJECT_NAME}_controller PRIVATE ${PROJECT_NAME})
