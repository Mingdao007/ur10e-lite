add_library(ur_wire STATIC
    io/dashboard_client.cpp io/net.cpp io/reverse_server.cpp
    io/rtde_client.cpp io/rtde_protocol.cpp io/tcp_diag.cpp
    wire/packet606.cpp)
target_compile_features(ur_wire PUBLIC cxx_std_20)
target_include_directories(ur_wire PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(ur_wire PUBLIC Eigen3::Eigen Threads::Threads)
if(BUILD_TESTING)
    add_executable(wire_loopback ../../tests/wire_loopback.cpp)
    target_link_libraries(wire_loopback PRIVATE ur_wire)
    add_test(NAME wire_loopback COMMAND wire_loopback)
    set_tests_properties(wire_loopback PROPERTIES TIMEOUT 15)
endif()
