cmake_minimum_required(VERSION 3.8)
project(airmouse_bringup)

# Pure resource package: launch files, YAML configuration and static TF setup
# for the AirMouse drone (NIDAR / Team Roxx Air Vehicles).

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
