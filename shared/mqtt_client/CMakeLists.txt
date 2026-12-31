find_path(BOOST_MQTT5_INCLUDE_DIR boost/mqtt5/mqtt_client.hpp
        HINTS ${Boost_INCLUDE_DIRS}
        DOC "Directory containing the Boost.MQTT5 headers"
        REQUIRED)

add_library(mqtt_client STATIC
        ../src/mqtt_client.cpp
        ../include/mqtt_client.hpp
)
target_include_directories(mqtt_client PUBLIC ../include)
target_include_directories(mqtt_client SYSTEM PUBLIC "${BOOST_MQTT5_INCLUDE_DIR}")
target_link_libraries(mqtt_client PUBLIC Boost::headers spdlog::spdlog)
target_compile_features(mqtt_client PUBLIC cxx_std_23)
