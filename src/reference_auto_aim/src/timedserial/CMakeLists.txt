CMAKE_MINIMUM_REQUIRED(VERSION 3.12)

find_package(Threads REQUIRED)

# [本地化-电脑+相机] MockDriver 是头文件实现；离线模式不编译真实 UART，
# 从而在电控协议确定前不依赖 RMCVSerial，也不会误发控制数据。
ADD_LIBRARY(timedserial OBJECT timed_serial.cpp)

if(USE_RMCVSERIAL)
    target_sources(timedserial PRIVATE UartIMU/uart_driver.cpp)
    target_link_libraries(timedserial RMCVSerial)
    target_compile_definitions(timedserial PUBLIC USE_RMCVSERIAL=1)
else()
    target_compile_definitions(timedserial PUBLIC USE_RMCVSERIAL=0)
endif()

# ROS 传输移入独立 communication 目标，本目标只保留定时任务和可选 UART。

# 设置C++标准
set_property(TARGET timedserial PROPERTY CXX_STANDARD 17)
