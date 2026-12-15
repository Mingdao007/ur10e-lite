add_library(ur_log STATIC log/tlog.cpp)
target_include_directories(ur_log PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(ur_log PUBLIC Threads::Threads)

if(BUILD_TESTING)
    add_executable(tlog_test ../../tests/tlog_test.cpp)
    target_link_libraries(tlog_test PRIVATE ur_log)
    set(samples "${CMAKE_CURRENT_BINARY_DIR}/samples")
    add_test(NAME tlog_native COMMAND tlog_test "${samples}")
    set_tests_properties(tlog_native PROPERTIES FIXTURES_SETUP tlog_samples)
    add_test(NAME tlog_python COMMAND Python3::Interpreter -B
        "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/tlog_reader.py" "${samples}")
    set_tests_properties(tlog_python PROPERTIES FIXTURES_REQUIRED tlog_samples)
endif()
