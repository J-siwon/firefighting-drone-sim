cmake_minimum_required(VERSION 3.8)
project(firedrone_description)

find_package(ament_cmake REQUIRED)

# Install Gazebo models and worlds so they ship in the install space
install(DIRECTORY models worlds
  DESTINATION share/${PROJECT_NAME}
)

# Add models/ and worlds/ to GZ_SIM_RESOURCE_PATH so model:// URIs resolve
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
