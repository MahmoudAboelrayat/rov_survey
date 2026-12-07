cmake_minimum_required(VERSION 3.8)
project(rov_survey)

# CMake 4 rejects the system jsoncpp config pulled in by gz-sim8; allow its old policy level
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

# Gazebo system plugin: DVL (gz.msgs.DVLVelocityTracking) -> ROS 2 TwistWithCovarianceStamped
add_library(DVLBridge SHARED src/DVLBridge.cc)
target_compile_features(DVLBridge PUBLIC cxx_std_17)
target_include_directories(DVLBridge PRIVATE include)
target_link_libraries(DVLBridge
  gz-sim8::gz-sim8
  gz-plugin2::register
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
)
install(TARGETS DVLBridge
  LIBRARY DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS rov_survey/thruster_allocation.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/depth_hold.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/odom_to_depth.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/controller.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/ekf.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/path_follower.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/odom_tf.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/object_detection.py
  DESTINATION lib/${PROJECT_NAME}) 
install(PROGRAMS rov_survey/a_star.py
  DESTINATION lib/${PROJECT_NAME}) 
install(PROGRAMS rov_survey/planer.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/random_obstacles.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS rov_survey/imu_covariance.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES rov_survey/PID.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch worlds models rviz config
  DESTINATION share/${PROJECT_NAME})
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
