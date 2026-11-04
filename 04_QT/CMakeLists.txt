cmake_minimum_required(VERSION 3.16)

project(BFSK_SerialTool VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort Charts)

qt_add_executable(BFSK_SerialTool
    main.cpp
    serialmanager.cpp
    serialmanager.h
    protocolparser.cpp
    protocolparser.h
    wellboreview.cpp
    wellboreview.h
    mainwindow.cpp
    mainwindow.h
)

target_link_libraries(BFSK_SerialTool PRIVATE
    Qt6::Widgets
    Qt6::SerialPort
    Qt6::Charts
)