# ROS 话题传输独立于 timedserial；后者只负责状态缓存和定时指令插值。
find_package(rclcpp REQUIRED)
find_package(interface REQUIRED)

add_library(communication OBJECT ros2/ros_topic_driver.cpp)
target_link_libraries(communication PUBLIC
    rclcpp::rclcpp
    interface::interface__rosidl_typesupport_cpp)
