cmake_minimum_required(VERSION 3.8)
project(arm_moveit_config)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install configuration, launch and rviz directories
install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

# Install executable python scripts
install(
  PROGRAMS
    scripts/pick_and_place_demo.py
    scripts/teleop_keyboard_servo.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
