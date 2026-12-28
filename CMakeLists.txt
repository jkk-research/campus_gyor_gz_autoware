cmake_minimum_required(VERSION 3.8)
project(campus_gyor_gz_autoware)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/autoware_vehicle.py scripts/autoware_perception.py scripts/autoware_sensing.py
  scripts/pointcloud_map.py DESTINATION lib/${PROJECT_NAME})

ament_package()
