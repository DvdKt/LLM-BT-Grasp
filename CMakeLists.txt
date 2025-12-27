cmake_minimum_required(VERSION 3.8)
project(llm_bt_grasp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(dsr_msgs2 REQUIRED)
find_package(common2 REQUIRED)

# Generate service interfaces
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GenerateBT.srv"
  "srv/DetectObjects.srv"
  "srv/EstimateGrasp.srv"
  "srv/Query.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

# Install Python modules (simplified structure)

# Install Python scripts
install(PROGRAMS
  scripts/speech_text_speech_node.py
  scripts/bt_executor_node.py
  scripts/detect_objects_server.py
  scripts/estimate_grasp_server.py
  scripts/generate_bt_server.py
  scripts/status_query_server.py
  scripts/doosan_behaviors.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
