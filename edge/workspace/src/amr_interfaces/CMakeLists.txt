cmake_minimum_required(VERSION 3.8)
project(amr_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/DetectedObject.msg
  srv/FindObjects.srv
  srv/ResolveObject.srv
  action/PickObject.action
  action/PlaceObject.action
  action/SearchObject.action
  action/ApproachObject.action
  action/BackUp.action
  DEPENDENCIES geometry_msgs vision_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
