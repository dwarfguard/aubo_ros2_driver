cmake_minimum_required(VERSION 3.22.1)
set(CMAKE_CXX_STANDARD 17)
cmake_policy(SET CMP0097 NEW)
project(aubo_ros2_driver)

add_definitions( -DROS_BUILD )

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  message("${PROJECT_NAME}: You did not request a specific build type: selecting 'RelWithDebInfo'.")
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

set(ENV{CPM_SOURCE_CACHE} $ENV{HOME}/.cache/CPM)

# 下载 aubo_sdk 发布包(二进制方式引入)
    if(NOT aubo_sdk_POPULATED)
        include(FetchContent)
		if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
			# 使用 ARM64 版本 SDK 的 URL
      message("${PROJECT_NAME}: current system processor type: selecting 'aarch64'.")
			set(SDK_URL "https://download.aubo-robotics.cn/sdk/aubo_sdk-0.24.1-rc.3-Linux_aarch64+318754d.zip")
		else()
			# 使用 x86_64 版本 SDK 的 URL
      message("${PROJECT_NAME}: current system processor type: selecting 'x86'.")
			# set(SDK_URL "https://download.aubo-robotics.cn/sdk/aubo_sdk-0.22.1-Linux_x86_64+2ed0c14.zip")
			set(SDK_URL "https://download.aubo-robotics.cn/sdk/aubo_sdk-0.24.1-rc.3-Linux_x86_64+318754d.zip")
		endif()
		
        FetchContent_Declare(
            aubo_sdk
			URL ${SDK_URL}
        )
        FetchContent_Populate(aubo_sdk)
    endif()
set(aubo_sdk_DIR ${aubo_sdk_SOURCE_DIR}/lib/cmake/aubo_sdk)
message("aubo_sdk_DIR" ${aubo_sdk_SOURCE_DIR}/lib/cmake/aubo_sdk)

message("aubo_sdk_SOURCE_DIR ${aubo_sdk_SOURCE_DIR}")

find_package(aubo_sdk REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(aubo_dashboard_msgs REQUIRED)
find_package(aubo_msgs REQUIRED)

# Qualification consumers use this ament-index resource to prove that the
# installed driver came from an exact, clean source revision. Uncommitted
# tracked changes deliberately make the identity unavailable rather than being
# attributed to HEAD.
set(ROBROSS_BUILD_IDENTITY_AVAILABLE false)
set(ROBROSS_BUILD_IDENTITY_COMMIT "")
set(ROBROSS_BUILD_IDENTITY_REPOSITORY "")
set(ROBROSS_BUILD_IDENTITY_REASON "Git source identity is unavailable")
find_package(Git QUIET)
if(Git_FOUND)
  set(git_status_directory "${CMAKE_CURRENT_SOURCE_DIR}")
  execute_process(
    COMMAND "${GIT_EXECUTABLE}" rev-parse --show-toplevel
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    RESULT_VARIABLE git_root_result
    OUTPUT_VARIABLE git_root
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  if(git_root_result EQUAL 0)
    set(git_status_directory "${git_root}")
  endif()
  execute_process(
    COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    RESULT_VARIABLE git_commit_result
    OUTPUT_VARIABLE git_commit
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  execute_process(
    COMMAND "${GIT_EXECUTABLE}" config --get remote.origin.url
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    RESULT_VARIABLE git_remote_result
    OUTPUT_VARIABLE git_remote
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  execute_process(
    COMMAND "${GIT_EXECUTABLE}" status --porcelain=v1 --untracked-files=all
      -- . ":(exclude).serena/**" ":(exclude)**/__pycache__/**"
      ":(exclude)**/*.pyc"
    WORKING_DIRECTORY "${git_status_directory}"
    RESULT_VARIABLE git_status_result
    OUTPUT_VARIABLE git_status
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
  if(git_root_result EQUAL 0 AND git_commit_result EQUAL 0 AND
      git_remote_result EQUAL 0 AND
      git_status_result EQUAL 0)
    set(ROBROSS_BUILD_IDENTITY_COMMIT "${git_commit}")
    set(ROBROSS_BUILD_IDENTITY_REPOSITORY "${git_remote}")
    if(git_status STREQUAL "")
      set(ROBROSS_BUILD_IDENTITY_AVAILABLE true)
      set(ROBROSS_BUILD_IDENTITY_REASON "")
    else()
      set(ROBROSS_BUILD_IDENTITY_REASON
        "tracked source changes are not represented by the commit")
    endif()
  endif()
endif()
foreach(identity_value
    ROBROSS_BUILD_IDENTITY_COMMIT
    ROBROSS_BUILD_IDENTITY_REPOSITORY
    ROBROSS_BUILD_IDENTITY_REASON)
  string(REPLACE "\\" "\\\\" ${identity_value} "${${identity_value}}")
  string(REPLACE "\"" "\\\"" ${identity_value} "${${identity_value}}")
endforeach()
configure_file(
  cmake/robross_build_identity.json.in
  robross_build_identity.json
  @ONLY)
ament_index_register_resource(robross_build_identity
  CONTENT_FILE "${CMAKE_CURRENT_BINARY_DIR}/robross_build_identity.json")

find_package(Boost REQUIRED)
find_package(Threads REQUIRED)
set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_manager
  controller_manager_msgs
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  std_srvs
  tf2_geometry_msgs
  aubo_msgs
  aubo_dashboard_msgs
)

add_compile_options(-Wall)
add_compile_options(-Wextra)
add_compile_options(-Wno-unused-parameter)


include_directories(
  include
  
  ${Boost_INCLUDE_DIRS}
  ${aubo_sdk_SOURCE_DIR}/include
  
)

install(PROGRAMS
  scripts/aubo_client_node.py
  scripts/test_aubo_jsonrpc.py
  DESTINATION lib/${PROJECT_NAME}
)

add_library(aubo_robot_driver_plugin 
  SHARED
  src/aubo_hardware_interface.cpp
)
target_link_libraries(aubo_robot_driver_plugin  aubo_sdk::aubo_sdk)
ament_target_dependencies(aubo_robot_driver_plugin ${${PROJECT_NAME}_EXPORTED_TARGETS} ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_include_directories(
  aubo_robot_driver_plugin
  PRIVATE
  include
)
add_executable(aubo_ros2_control_node
  src/aubo_ros2_control_node.cpp
)

ament_target_dependencies(aubo_ros2_control_node 
    controller_manager 
    rclcpp)

pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)
install(
  TARGETS aubo_ros2_control_node 
  DESTINATION lib/${PROJECT_NAME}
)
install(
  TARGETS aubo_robot_driver_plugin
  DESTINATION lib
)
ament_export_include_directories(
  include
)
ament_export_libraries(
  aubo_robot_driver_plugin
)
install(DIRECTORY include/
  DESTINATION include
)
install(PROGRAMS ${aubo_sdk_SOURCE_DIR}/lib/libaubo_sdkd.so
  DESTINATION lib
)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
ament_python_install_package(${PROJECT_NAME})

#install(DIRECTORY config launch
#  DESTINATION share/${PROJECT_NAME}
#)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # ServoTimingStats is header-only and free of ROS/SDK deps.  The telemetry
  # handoff test also uses the header-only boost::lockfree::spsc_queue, so the
  # test still links nothing but gtest — it only needs Boost's include path.
  ament_add_gtest(test_servo_timing_stats test/test_servo_timing_stats.cpp)
  target_include_directories(test_servo_timing_stats PRIVATE
    include
    ${Boost_INCLUDE_DIRS})
  ament_add_gtest(test_rtde_state_watchdog test/test_rtde_state_watchdog.cpp)
  target_include_directories(test_rtde_state_watchdog PRIVATE include)
  ament_add_gtest(test_rtde_delivery_stats test/test_rtde_delivery_stats.cpp)
  target_include_directories(test_rtde_delivery_stats PRIVATE include)
  ament_add_gtest(test_rtde_state_validation test/test_rtde_state_validation.cpp)
  target_include_directories(test_rtde_state_validation PRIVATE include)
  ament_add_pytest_test(test_rtde_launch test/test_rtde_launch.py)
endif()

ament_package()
