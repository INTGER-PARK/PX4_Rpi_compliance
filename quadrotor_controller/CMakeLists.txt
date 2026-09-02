cmake_minimum_required(VERSION 3.8)
project(quadrotor_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(std_msgs REQUIRED)

# 기존 실행 이름을 유지한다.
add_executable(dynamixel_fix src/dynamixel_fix.cpp)
target_include_directories(dynamixel_fix PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(dynamixel_fix PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(dynamixel_fix rclcpp std_msgs dynamixel_sdk)

# CM4 + XC330-M288-T 구성을 명확히 나타내는 새 실행 이름이다.
# 기존 launch/스크립트 호환성을 위해 dynamixel_fix와 동일한 소스를 사용한다.
add_executable(dynamixel_xc330 src/dynamixel_fix.cpp)
target_include_directories(dynamixel_xc330 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(dynamixel_xc330 PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(dynamixel_xc330 rclcpp std_msgs dynamixel_sdk)

install(TARGETS dynamixel_fix dynamixel_xc330
  DESTINATION lib/${PROJECT_NAME})


# ---------------- dynamixel_reboot ----------------
add_executable(dynamixel_reboot src/dynamixel_reboot.cpp)
target_include_directories(dynamixel_reboot PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(dynamixel_reboot PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(dynamixel_reboot rclcpp dynamixel_sdk)

install(TARGETS dynamixel_reboot
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
