# Radio telemetry packet format (header-only), shared with the ground station.
# Link with: target_link_libraries(<target> Telemetry)
add_library(Telemetry INTERFACE)
target_include_directories(Telemetry INTERFACE ${CMAKE_CURRENT_LIST_DIR})
