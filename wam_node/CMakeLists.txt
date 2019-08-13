cmake_minimum_required(VERSION 3.5)
project(wam_node)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package (sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package (rclcpp REQUIRED)
find_package(wam_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

find_package(Barrett REQUIRED)
include_directories(${BARRETT_INCLUDE_DIRS})
link_directories(${BARRETT_LIBRARY_DIRS})
add_definitions(${BARRETT_DEFINITIONS})

##add executables
add_executable(wam_node
  src/wam_node.cpp
)
ament_target_dependencies(wam_node
  "rclcpp"
  "sensor_msgs"
  "geometry_msgs"
  "trajectory_msgs"
  "wam_srvs"
  "Barrett"
)

add_executable(wam_moveHome_sim
  src/sim/wam_moveToHome_sim.cpp
)

ament_target_dependencies(wam_moveHome_sim
  "rclcpp"
  "sensor_msgs"
  "trajectory_msgs"
  "wam_srvs"
)
target_link_libraries(wam_node ${BARRETT_LIBRARIES})

add_executable(wam_test
  src/wam_testcallservice.cpp
)
ament_target_dependencies(wam_test
  "rclcpp"
  "sensor_msgs"
  "trajectory_msgs"
  "wam_srvs"
)
#install
install(TARGETS
  wam_node
DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  wam_moveHome_sim
DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  wam_test
DESTINATION lib/${PROJECT_NAME}
)
###Define launch file
#install(DIRECTORY
 # launch
 # DESTINATION share/${PROJECT_NAME}
#) 

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

