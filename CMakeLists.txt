cmake_minimum_required(VERSION 3.8)
project(storm_gazebo_magnet)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-sim REQUIRED)

foreach(name dipole_magnet dipole_magnet_pair)
  add_library(storm_gazebo_${name} SHARED src/${name}.cc)
  target_compile_features(storm_gazebo_${name} PRIVATE cxx_std_17)
  target_include_directories(storm_gazebo_${name} PRIVATE include)
  target_link_libraries(
    storm_gazebo_${name}
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    gz-plugin::register
    gz-sim::gz-sim
    rclcpp::rclcpp
  )
  install(TARGETS storm_gazebo_${name} DESTINATION lib)
endforeach()

install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_dipole_interaction test/test_dipole_interaction.cc)
  target_include_directories(test_dipole_interaction PRIVATE include)
  target_link_libraries(test_dipole_interaction gz-sim::gz-sim)

  ament_add_pytest_test(
    test_plugins test/test_plugins.py
    APPEND_ENV GZ_SIM_SYSTEM_PLUGIN_PATH=$<TARGET_FILE_DIR:storm_gazebo_dipole_magnet>
  )
endif()

ament_package()
