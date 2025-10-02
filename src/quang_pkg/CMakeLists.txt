cmake_minimum_required(VERSION 3.8)
project(quang_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(px4_msgs REQUIRED)     
find_package(shape_info REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)


# Create cpp executables 
add_executable(landing src/landing.cpp)
ament_target_dependencies(landing rclcpp px4_msgs shape_info std_msgs geometry_msgs nav_msgs)

# add_executable(auto_166 src/auto_166.cpp)
# ament_target_dependencies(auto_166 rclcpp px4_msgs shape_info std_msgs)

# add_executable(auto_mode_24_4 src/auto_mode_24_4.cpp)
# ament_target_dependencies(auto_mode_24_4 rclcpp px4_msgs shape_info std_msgs)

# add_executable(test_position src/test_position.cpp)
# ament_target_dependencies(test_position rclcpp px4_msgs shape_info std_msgs)

# Install cpp executables 
install(TARGETS
#point_to_point
#position_hold
landing
# auto_166
  # auto_mode_24_4                                  
  # test_position
  
DESTINATION lib/${PROJECT_NAME})

# Install py modules 
ament_python_install_package(${PROJECT_NAME})

# Install py                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       
install(PROGRAMS
  quang_pkg/img_detect.py
  quang_pkg/read_gimbal.py
  DESTINATION lib/${PROJECT_NAME})

# Install launch directory
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
