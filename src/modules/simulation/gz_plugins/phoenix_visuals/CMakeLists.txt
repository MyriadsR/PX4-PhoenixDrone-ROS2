add_library(PhoenixVisuals SHARED PhoenixVisuals.cpp)
target_link_libraries(PhoenixVisuals PRIVATE
    gz-plugin${gz-plugin_VERSION_MAJOR}::gz-plugin${gz-plugin_VERSION_MAJOR}
    gz-sim${gz-sim_VERSION_MAJOR}::gz-sim${gz-sim_VERSION_MAJOR}
)
