cmake_minimum_required(VERSION 3.24)
project(rmcs_core)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=c11")
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-packed-bitfield-compat")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

set(BUILD_STATIC_LIBRMCS ON CACHE BOOL "Build static librmcs SDK" FORCE)
set(RMCS_LIBRMCS_SOURCE_DIR "" CACHE PATH "Local librmcs SDK source directory (overrides the release)")
if(NOT RMCS_LIBRMCS_SOURCE_DIR AND EXISTS "/workspaces/RMCS/librmcs-sdk/host/CMakeLists.txt")
    set(RMCS_LIBRMCS_SOURCE_DIR "/workspaces/RMCS/librmcs-sdk")
endif()
if(NOT DEFINED LIBRMCS_PROJECT_VERSION OR LIBRMCS_PROJECT_VERSION STREQUAL "")
    set(LIBRMCS_PROJECT_VERSION "3.4.0-latency-id" CACHE STRING "" FORCE)
endif()
if(NOT DEFINED LIBRMCS_DEBIAN_VERSION OR LIBRMCS_DEBIAN_VERSION STREQUAL "")
    set(LIBRMCS_DEBIAN_VERSION "3.4.0~latencyid" CACHE STRING "" FORCE)
endif()
if(NOT DEFINED FETCHCONTENT_SOURCE_DIR_LIBRMCS_SOEM AND EXISTS "/workspaces/RMCS/rmcs_ws/build/rmcs_core/_deps/librmcs_soem-src")
    set(FETCHCONTENT_SOURCE_DIR_LIBRMCS_SOEM "/workspaces/RMCS/rmcs_ws/build/rmcs_core/_deps/librmcs_soem-src" CACHE PATH "" FORCE)
endif()
option(RMCS_ENABLE_ULTRA_ETHERCAT "Enable the Ultra EtherCAT transport in librmcs" ON)
if(RMCS_ENABLE_ULTRA_ETHERCAT)
    set(LIBRMCS_ENABLE_ETHERCAT ON)
endif()

if(RMCS_LIBRMCS_SOURCE_DIR)
    cmake_path(ABSOLUTE_PATH RMCS_LIBRMCS_SOURCE_DIR NORMALIZE)
    set(librmcs_cmake_source_dir "${RMCS_LIBRMCS_SOURCE_DIR}")
    if(NOT EXISTS "${librmcs_cmake_source_dir}/CMakeLists.txt")
        string(APPEND librmcs_cmake_source_dir "/host")
    endif()
    if(NOT EXISTS "${librmcs_cmake_source_dir}/CMakeLists.txt")
        message(FATAL_ERROR "Local librmcs SDK not found at '${RMCS_LIBRMCS_SOURCE_DIR}'.")
    endif()
    message(STATUS "Using local librmcs SDK from ${RMCS_LIBRMCS_SOURCE_DIR}")
    add_subdirectory("${librmcs_cmake_source_dir}" "${CMAKE_CURRENT_BINARY_DIR}/librmcs-sdk")
else()
    include(FetchContent)
    FetchContent_Declare(
        librmcs
        URL https://github.com/Alliance-Algorithm/librmcs/releases/download/v3.4.0b0/librmcs-sdk-src-3.4.0-beta.0-debug.zip
        URL_HASH SHA256=533364b7944806ae1aa3c7f54c52c78d610fb1226b7a1214938ed5f08b8c01e1
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(librmcs)
endif()

file(GLOB_RECURSE PROJECT_SOURCE CONFIGURE_DEPENDS
    ${PROJECT_SOURCE_DIR}/src/*.cpp
    ${PROJECT_SOURCE_DIR}/src/*.c
)

ament_auto_add_library(
    ${PROJECT_NAME} SHARED
    ${PROJECT_SOURCE}
)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME} librmcs-sdk)

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)

ament_auto_package()
