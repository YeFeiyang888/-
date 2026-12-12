cmake_minimum_required(VERSION 3.20)
project(rm_control LANGUAGES CXX)

# 源码含中文注释：MSVC 必须加 /utf-8，否则会按 GBK 解析注释并产生 C4819/语法错误
if(MSVC)
    add_compile_options("/utf-8")
endif()

set(CMAKE_CXX_EXTENSIONS OFF)

# 1. 源文件（纯标准库，不依赖 OpenCV / Eigen）
# 【命名】目标名用 rm_control 而不是 control：与 io 的 rm_comm 保持同一前缀，
#         避免并入整体工程后与将来新增的 control 目标撞名
add_library(rm_control STATIC
    src/ballistics.cpp
    src/fire_control.cpp
)

# 2. 头文件目录 + C++17 要求（PUBLIC：集成 rm_comm 时自动继承 cxx_std_17）
target_include_directories(rm_control PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_features(rm_control PUBLIC cxx_std_17)

# 3. 编译告警：与统一验证脚本 verify-control.sh 的 g++ 口径保持一致
if(MSVC)
    set(CONTROL_WARNING_OPTIONS /W4 /permissive-)
else()
    set(CONTROL_WARNING_OPTIONS -Wall -Wextra -Wpedantic)
endif()
target_compile_options(rm_control PRIVATE ${CONTROL_WARNING_OPTIONS})

# 可选：把告警视为错误（CI 用，默认关闭以免集成方编译器版本告警差异阻塞构建）
option(CONTROL_WARNINGS_AS_ERRORS "把 control 模块的编译告警视为错误" OFF)
if(CONTROL_WARNINGS_AS_ERRORS)
    if(MSVC)
        target_compile_options(rm_control PRIVATE /WX)
    else()
        target_compile_options(rm_control PRIVATE -Werror)
    endif()
endif()

# 4. 自检程序：只在独立构建（本目录作为顶层）或显式 -DCONTROL_BUILD_TESTS=ON 时构建，
#    避免集成 rm_comm 后生产构建里永远顺带编译测试程序
include(CTest)
option(CONTROL_BUILD_TESTS "构建 control 模块自检程序" OFF)
set(CONTROL_IS_TOP_LEVEL OFF)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(CONTROL_IS_TOP_LEVEL ON)
endif()
if(BUILD_TESTING AND (CONTROL_IS_TOP_LEVEL OR CONTROL_BUILD_TESTS))
    add_executable(test_control tests/test_control.cpp)
    target_link_libraries(test_control PRIVATE rm_control)
    target_compile_options(test_control PRIVATE ${CONTROL_WARNING_OPTIONS})
    add_test(NAME control_tests COMMAND test_control)
endif()
