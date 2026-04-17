cmake_minimum_required(VERSION 3.16)
project(nishanth_cartesian_admittance_controller LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wconversion)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  geometry_msgs
  std_msgs
  kdl_parser
  orocos_kdl
  urdf
  tf2_eigen
)

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(Eigen3 REQUIRED)
foreach(dep IN LISTS THIS_PACKAGE_INCLUDE_DEPENDS)
  find_package(${dep} REQUIRED)
endforeach()

# ---- Generated parameter library ---------------------------------------------
generate_parameter_library(
  nishanth_cartesian_admittance_controller_parameters
  src/nishanth_cartesian_admittance_controller_parameters.yaml
)

# ---- Plugin library ----------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  src/nishanth_cartesian_admittance_controller.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    nishanth_cartesian_admittance_controller_parameters
    Eigen3::Eigen
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

target_compile_definitions(${PROJECT_NAME} PRIVATE "NISHANTH_CARTESIAN_ADMITTANCE_CONTROLLER_BUILDING_DLL")

pluginlib_export_plugin_description_file(controller_interface
  nishanth_cartesian_admittance_controller_plugin.xml)

# ---- Install -----------------------------------------------------------------
install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS
    ${PROJECT_NAME}
    nishanth_cartesian_admittance_controller_parameters
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES nishanth_cartesian_admittance_controller_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

# ---- Testing -----------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS} Eigen3)
ament_package()
