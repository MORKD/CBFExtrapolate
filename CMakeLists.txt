cmake_minimum_required(VERSION 3.21)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if ("${CMAKE_SYSTEM_NAME}" STREQUAL "iOS" OR IOS)
    set(CMAKE_OSX_ARCHITECTURES "arm64")
else()
    set(CMAKE_OSX_ARCHITECTURES "arm64;x86_64")
endif()
set(CMAKE_CXX_VISIBILITY_PRESET hidden)

project(CBFExtrapolate VERSION 1.0.0)

# src/displaylink.mm is Objective-C++ (CADisplayLink has no C API), and only
# exists for the iOS target. OBJCXX isn't enabled in the project() call
# above because doing so unconditionally would make CMake look for an
# Objective-C++ compiler on Windows/Android too and fail those builds, so
# it's enabled here instead, gated the same way the existing QuartzCore
# linking below already is.
if(IOS)
    enable_language(OBJCXX)
endif()

# Add all source files inside src (recursively)
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS src/*.cpp)
if(IOS)
    file(GLOB_RECURSE OBJCXX_SOURCES CONFIGURE_DEPENDS src/*.mm)
    list(APPEND SOURCES ${OBJCXX_SOURCES})
endif()

# Set up the mod binary
add_library(${PROJECT_NAME} SHARED ${SOURCES})
target_include_directories(${PROJECT_NAME} PRIVATE src)

if (NOT DEFINED ENV{GEODE_SDK})
    message(FATAL_ERROR "Unable to find Geode SDK! Please define GEODE_SDK environment variable to point to Geode")
else()
    message(STATUS "Found Geode: $ENV{GEODE_SDK}")
endif()

add_subdirectory($ENV{GEODE_SDK} ${CMAKE_CURRENT_BINARY_DIR}/geode)

# Set up dependencies, resources, and link Geode.
setup_geode_mod(${PROJECT_NAME})

if(IOS)
    target_compile_options(GeodeBindings PUBLIC -include fmod.hpp)
    target_link_libraries(${PROJECT_NAME} "-framework QuartzCore")
endif()

