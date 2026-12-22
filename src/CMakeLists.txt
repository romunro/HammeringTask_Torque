set(controller_SRC
  HammeringTask_Torque.cpp
  HammerImuSubscriber.cpp
  Parameters.cpp
  Logging.cpp
  GUI.cpp
  alignment/ImpactWrenchAnalyzer.cpp
  alignment/AlignmentUpdater.cpp
  mobility/MobilityOptimizerWorker.cpp
)

set(controller_HDR
  HammeringTask_Torque.h
  HammerImuSubscriber.h
  Parameters.h
)

add_library(${PROJECT_NAME} SHARED ${controller_SRC} ${controller_HDR})
set_target_properties(${PROJECT_NAME} PROPERTIES COMPILE_FLAGS "-DHammeringTask_Torque_EXPORTS")
target_compile_definitions(${PROJECT_NAME} PRIVATE
  MC_HAMMERING_CONFIG_DIR="${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/HammeringTask_Torque"
)

target_include_directories(${PROJECT_NAME} PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)

# Joystick EE jogging (header-only mc_joystick_plugin::joystick_inputs target)
find_package(mc_joystick_plugin REQUIRED)
target_include_directories(${PROJECT_NAME} PRIVATE ${mc_joystick_plugin_INCLUDE_DIRS})

target_link_libraries(${PROJECT_NAME} PUBLIC
  mc_rtc::mc_control_fsm
  mc_joystick_plugin::joystick_inputs
)
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION "${MC_RTC_LIBDIR}"
  LIBRARY DESTINATION "${MC_RTC_LIBDIR}"
  RUNTIME DESTINATION bin)

add_controller(${PROJECT_NAME}_controller lib.cpp "")
find_package(visualization_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)

target_link_libraries(${PROJECT_NAME}_controller PUBLIC ${PROJECT_NAME})
target_link_libraries(${PROJECT_NAME} PUBLIC mc_rtc::mc_rtc_ros ${catkin_LIBRARIES})
if(rclcpp_FOUND AND sensor_msgs_FOUND)
  target_compile_definitions(${PROJECT_NAME} PRIVATE HAMMER_HAS_ROS2_IMU=1)
  ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp sensor_msgs)
else()
  message(WARNING "rclcpp or sensor_msgs not found; HammerImuSubscriber will be compiled as a no-op.")
endif()

add_executable(test_peak_torque_cbf ${CMAKE_CURRENT_SOURCE_DIR}/../test/test_peak_torque_cbf.cpp)
target_link_libraries(test_peak_torque_cbf PRIVATE ${PROJECT_NAME})

add_executable(test_alignment_estimator ${CMAKE_CURRENT_SOURCE_DIR}/../tests/test_alignment_estimator.cpp)
target_link_libraries(test_alignment_estimator PRIVATE ${PROJECT_NAME})

add_executable(test_mobility_optimizer ${CMAKE_CURRENT_SOURCE_DIR}/../tests/test_mobility_optimizer.cpp)
target_link_libraries(test_mobility_optimizer PRIVATE ${PROJECT_NAME})

add_subdirectory(states)