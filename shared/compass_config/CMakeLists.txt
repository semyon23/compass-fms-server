cmake_minimum_required(VERSION 3.21)
project(compass_config LANGUAGES CXX)

find_package(yaml-cpp CONFIG REQUIRED)
add_library(compass_config STATIC
    src/Yaml.cpp
    src/FmsConfig.cpp
    src/Validation.cpp
    src/ConfigStore.cpp
    src/Startup.cpp
)
add_library(compass_config::compass_config ALIAS compass_config)
target_compile_features(compass_config PUBLIC cxx_std_23)
target_include_directories(compass_config PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
target_link_libraries(compass_config PRIVATE yaml-cpp::yaml-cpp)

# YAML adapters can be used without the FMS settings model.
add_library(compass_yaml INTERFACE)
add_library(compass_config::yaml ALIAS compass_yaml)
target_link_libraries(compass_yaml INTERFACE compass_config yaml-cpp::yaml-cpp)
set_target_properties(compass_config PROPERTIES CXX_EXTENSIONS OFF)

option(COMPASS_CONFIG_BUILD_TESTS "Build standalone configuration tests" OFF)
if(COMPASS_CONFIG_BUILD_TESTS OR FMS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
