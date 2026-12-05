cmake_minimum_required(VERSION 3.20)
project(rm_comm LANGUAGES CXX)
if(MSVC)
    add_compile_options("/utf-8")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 1. OpenCV
set(OpenCV_DIR "D:/opencv/opencv/build") # 改成你实际的 OpenCVConfig.cmake 所在路径
find_package(OpenCV REQUIRED)

# 2. 迈德威视 SDK
set(MVSDK_INCLUDE "D:/mindvision/Demo/VC++/Include")
set(MVSDK_LIB "D:/mindvision/SDK/X64/MVCAMSDK_X64.lib")
set(MVSDK_BIN "D:/mindvision/SDK/X64")

# 3. 源文件
add_executable(rm_comm
    src/main.cpp
    src/crc.cpp
    src/serial_port.cpp
    src/dummy_camera.cpp
    src/mindvision_camera.cpp
)

# 4. 头文件目录
target_include_directories(rm_comm PRIVATE 
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${MVSDK_INCLUDE}
    ${OpenCV_INCLUDE_DIRS}
)

# 5. 链接库
target_link_libraries(rm_comm PRIVATE 
    ${OpenCV_LIBS}
    ${MVSDK_LIB}
)

# 6. 自动复制 DLL
if(WIN32)
    add_custom_command(TARGET rm_comm POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${MVSDK_BIN}/MVCAMSDK_X64.dll"
        $<TARGET_FILE_DIR:rm_comm>
    )
    add_custom_command(TARGET rm_comm POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_RUNTIME_DLLS:rm_comm>
        $<TARGET_FILE_DIR:rm_comm>
        COMMAND_EXPAND_LISTS
    )
endif()