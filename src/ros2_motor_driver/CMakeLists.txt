cmake_minimum_required(VERSION 3.8)
project(ros2_motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_path(PIGPIO_INCLUDE_DIR pigpio.h PATHS /usr/local/include NO_DEFAULT_PATH)

find_library(PIGPIO_BIN pigpio PATHS /usr/local/lib NO_DEFAULT_PATH)



add_library(motor_driver_lib SHARED src/motordriver.cpp)
target_include_directories(motor_driver_lib PUBLIC include)
target_link_libraries(motor_driver_lib PRIVATE pigpio pthread)

add_library(ros2_motor_driver SHARED src/differential_controller.cpp)
target_include_directories(ros2_motor_driver PRIVATE include)
target_link_libraries(ros2_motor_driver
  PUBLIC
  hardware_interface::hardware_interface
  rclcpp::rclcpp
  motor_driver_lib
  PRIVATE
  rclcpp_lifecycle::rclcpp_lifecycle
  pluginlib::pluginlib
  Boost::boost
)

pluginlib_export_plugin_description_file(hardware_interface plugins.xml)


#add_executable(MotorWrapper test/MotorWrapper.cpp)
#target_link_libraries(MotorWrapper motor_driver_lib)
#ament_target_dependencies(MotorWrapper rclcpp std_msgs geometry_msgs)

#add_executable(motortest test/motortest.cpp)
#target_link_libraries(motortest motor_driver_lib)
#ament_target_dependencies(motortest rclcpp std_msgs geometry_msgs)

set(ROS2_MOTOR_DRIVER_RPATH "$ORIGIN/../../lib")
set_target_properties(motor_driver_lib ros2_motor_driver PROPERTIES
  BUILD_RPATH "${ROS2_MOTOR_DRIVER_RPATH}"
  INSTALL_RPATH "${ROS2_MOTOR_DRIVER_RPATH}"
)

ament_export_libraries(motor_driver_lib)

install(TARGETS motor_driver_lib ros2_motor_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch/
  DESTINATION launch
)

ament_package()
