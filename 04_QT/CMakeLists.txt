cmake_minimum_required(VERSION 3.16)

project(BFSK_SerialTool VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets SerialPort Charts)

set(APP_SOURCES
    main.cpp
    serialmanager.cpp
    serialmanager.h
    protocolparser.cpp
    protocolparser.h
    wellboreview.cpp
    wellboreview.h
    mainwindow.cpp
    mainwindow.h
    resources.qrc
)

# Windows：通过 .rc 把图标嵌入 exe（资源管理器文件图标）
if(WIN32)
    list(APPEND APP_SOURCES app.rc)
endif()

# WIN32：链接为 GUI 子系统（-mwindows），双击 exe 不再弹出黑色控制台窗口
qt_add_executable(BFSK_SerialTool WIN32
    ${APP_SOURCES}
)

target_link_libraries(BFSK_SerialTool PRIVATE
    Qt6::Widgets
    Qt6::SerialPort
    Qt6::Charts
)