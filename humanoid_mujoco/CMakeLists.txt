cmake_minimum_required(VERSION 3.12)
project(humanoid_mujoco)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(g1_omni_controller SHARED src/g1_omni_controller.cpp)
target_compile_features(g1_omni_controller PRIVATE cxx_std_17)
ament_target_dependencies(g1_omni_controller
  geometry_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib
  rclcpp rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_core g1_omni_controller.xml)
install(TARGETS g1_omni_controller LIBRARY DESTINATION lib)

list(APPEND CMAKE_MODULE_PATH
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../../components/simulation/mujoco/cmake
)
find_package(MuJoCo REQUIRED)

find_path(HUMANOID_COMMON_INCLUDE_DIR
  NAMES robot_base.h transport_executor.h
  HINTS
    "$ENV{SDK_ROOT}/output/staging"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../../output/staging"
    "${CMAKE_INSTALL_PREFIX}"
  PATH_SUFFIXES include
)
find_path(MUJOCO_SIM_INCLUDE_DIR
  NAMES mujoco_sim.h
  HINTS
    "$ENV{SDK_ROOT}/output/staging"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../../output/staging"
    "${CMAKE_INSTALL_PREFIX}"
  PATH_SUFFIXES include
)
find_library(ROBOT_BASE_LIB robot_base
  HINTS "$ENV{SDK_ROOT}/output/staging" "${CMAKE_CURRENT_SOURCE_DIR}/../../../../output/staging" "${CMAKE_INSTALL_PREFIX}"
  PATH_SUFFIXES lib
)
find_library(TRANSPORT_EXECUTOR_LIB transport_executor
  HINTS "$ENV{SDK_ROOT}/output/staging" "${CMAKE_CURRENT_SOURCE_DIR}/../../../../output/staging" "${CMAKE_INSTALL_PREFIX}"
  PATH_SUFFIXES lib
)
find_library(MUJOCO_SIM_LIB mujoco_sim
  HINTS "$ENV{SDK_ROOT}/output/staging" "${CMAKE_CURRENT_SOURCE_DIR}/../../../../output/staging" "${CMAKE_INSTALL_PREFIX}"
  PATH_SUFFIXES lib
)

if(NOT HUMANOID_COMMON_INCLUDE_DIR OR NOT MUJOCO_SIM_INCLUDE_DIR OR NOT MUJOCO_INCLUDE_DIR
  OR NOT ROBOT_BASE_LIB OR NOT TRANSPORT_EXECUTOR_LIB OR NOT MUJOCO_SIM_LIB OR NOT MUJOCO_LIB)
  message(FATAL_ERROR
    "humanoid_mujoco dependencies not found. Build components/simulation/mujoco "
    "and application/native/humanoid_common first, or set SDK_ROOT/output/staging.")
endif()

get_filename_component(HUMANOID_COMMON_LIB_DIR "${TRANSPORT_EXECUTOR_LIB}" DIRECTORY)
get_filename_component(MUJOCO_SIM_LIB_DIR "${MUJOCO_SIM_LIB}" DIRECTORY)

add_executable(g1_mujoco_rgbd_driver_node src/g1_mujoco_rgbd_driver_node.cpp)
target_compile_features(g1_mujoco_rgbd_driver_node PRIVATE cxx_std_17)
target_include_directories(g1_mujoco_rgbd_driver_node PRIVATE
  ${HUMANOID_COMMON_INCLUDE_DIR} ${MUJOCO_SIM_INCLUDE_DIR} ${MUJOCO_INCLUDE_DIR})
ament_target_dependencies(g1_mujoco_rgbd_driver_node
  builtin_interfaces geometry_msgs nav_msgs rclcpp rosgraph_msgs sensor_msgs tf2_ros)
target_link_libraries(g1_mujoco_rgbd_driver_node
  ${MUJOCO_SIM_LIB} ${TRANSPORT_EXECUTOR_LIB} ${ROBOT_BASE_LIB} ${MUJOCO_LIB} pthread)
set_target_properties(g1_mujoco_rgbd_driver_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR};${MUJOCO_SIM_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR};${MUJOCO_SIM_LIB_DIR}")

add_executable(humanoid_rl_mujoco_lidar_driver_node
  src/humanoid_rl_mujoco_lidar_driver_node.cpp
)
target_include_directories(humanoid_rl_mujoco_lidar_driver_node PRIVATE
  ${HUMANOID_COMMON_INCLUDE_DIR}
  ${MUJOCO_SIM_INCLUDE_DIR}
  ${MUJOCO_INCLUDE_DIR}
)
ament_target_dependencies(humanoid_rl_mujoco_lidar_driver_node
  builtin_interfaces
  geometry_msgs
  nav_msgs
  rclcpp
  rosgraph_msgs
  sensor_msgs
  tf2_ros
)
target_link_libraries(humanoid_rl_mujoco_lidar_driver_node
  ${MUJOCO_SIM_LIB}
  ${TRANSPORT_EXECUTOR_LIB}
  ${ROBOT_BASE_LIB}
  ${MUJOCO_LIB}
  pthread
)
set_target_properties(humanoid_rl_mujoco_lidar_driver_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR};${MUJOCO_SIM_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR};${MUJOCO_SIM_LIB_DIR}"
)

install(TARGETS g1_mujoco_rgbd_driver_node humanoid_rl_mujoco_lidar_driver_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(FILES README_linglong.md README_g1.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_g1_omni_controller test/test_g1_omni_controller.cpp)
  target_compile_features(test_g1_omni_controller PRIVATE cxx_std_17)
  target_include_directories(test_g1_omni_controller PRIVATE src)
  ament_target_dependencies(test_g1_omni_controller geometry_msgs nav2_costmap_2d)
  add_test(NAME g1_omni_controller COMMAND test_g1_omni_controller)
  add_executable(test_g1_rgbd_model test/test_g1_rgbd_model.cpp)
  target_compile_features(test_g1_rgbd_model PRIVATE cxx_std_17)
  target_include_directories(test_g1_rgbd_model PRIVATE
    src ${HUMANOID_COMMON_INCLUDE_DIR} ${MUJOCO_SIM_INCLUDE_DIR} ${MUJOCO_INCLUDE_DIR})
  target_link_libraries(test_g1_rgbd_model ${MUJOCO_LIB})
  set(G1_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../application/native/humanoid_unitree_g1/resources/xml")
  add_test(NAME g1_rgbd_model COMMAND test_g1_rgbd_model
    "${G1_MODEL_DIR}/scene.xml" "${G1_MODEL_DIR}/scene_rgbd.xml")
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
