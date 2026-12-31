cmake_minimum_required(VERSION 3.16)
project(xsens_mvn_client VERSION 0.0.1 LANGUAGES CXX)

# Options:
#   WITH_EXAMPLES       ON   the program xsens_mvn_monitor
#   WITH_TESTS          OFF  the unit tests for ctest, and the programs feature_test and
#                            performance_test, which need MVN (gtest)
#   ENABLE_SANITIZER    ""   address or thread
#   BUILD_SHARED_LIBS   OFF  a shared library instead of a static one

option(WITH_EXAMPLES "Build xsens_mvn_monitor" ON)
option(WITH_TESTS "Build the tests" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)  # a ROS component is a shared library
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(cmake/compiler_options.cmake)
include(cmake/sanitizers.cmake)

find_package(Threads REQUIRED)
find_path(ASIO_INCLUDE_DIR asio.hpp REQUIRED)  # only headers: the package libasio-dev

# --- the library ---

add_library(xsens_mvn_client
    src/client/client.cpp
    src/client/critical.cpp
    src/client/types.cpp
    src/connection/datagram.cpp
    src/connection/remote_control.cpp
    src/connection/stream.cpp
    src/connection/udp_port.cpp
    src/sensors/body.cpp
    src/timing/mvn_clock.cpp
    src/timing/rate_meter.cpp
    src/timing/sample_clock.cpp
)
add_library(xsens_mvn_client::xsens_mvn_client ALIAS xsens_mvn_client)
target_include_directories(xsens_mvn_client
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        src
)
target_include_directories(xsens_mvn_client SYSTEM PRIVATE ${ASIO_INCLUDE_DIR})
target_compile_definitions(xsens_mvn_client PRIVATE ASIO_STANDALONE ASIO_NO_DEPRECATED)
target_compile_features(xsens_mvn_client PUBLIC cxx_std_17)
target_link_libraries(xsens_mvn_client PRIVATE Threads::Threads)
target_apply_compiler_options(xsens_mvn_client)
target_enable_sanitizer(xsens_mvn_client)

# --- the example ---

if(WITH_EXAMPLES)
    add_executable(xsens_mvn_monitor examples/xsens_mvn_monitor.cpp)
    target_link_libraries(xsens_mvn_monitor PRIVATE xsens_mvn_client Threads::Threads)
    target_apply_compiler_options(xsens_mvn_monitor)
    target_enable_sanitizer(xsens_mvn_monitor)
    install(TARGETS xsens_mvn_monitor RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# --- the tests ---

if(WITH_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)
    include(GoogleTest)
    add_executable(unit_test
        tests/unit/body_test.cpp
        tests/unit/client_test.cpp
        tests/unit/datagram_test.cpp
        tests/unit/mvn_clock_test.cpp
        tests/unit/rate_meter_test.cpp
        tests/unit/remote_control_test.cpp
        tests/unit/sample_clock_test.cpp
        tests/unit/settings_test.cpp
        tests/unit/stream_test.cpp
    )
    target_include_directories(unit_test PRIVATE src)
    target_include_directories(unit_test SYSTEM PRIVATE ${ASIO_INCLUDE_DIR})
    target_compile_definitions(unit_test PRIVATE ASIO_STANDALONE ASIO_NO_DEPRECATED)
    target_link_libraries(unit_test PRIVATE xsens_mvn_client GTest::gtest_main Threads::Threads)
    gtest_discover_tests(unit_test)

    # With hardware. ctest does not know these two: a person starts them.
    add_executable(feature_test tests/hardware/feature_test.cpp)
    add_executable(performance_test tests/hardware/performance_test.cpp)
    target_link_libraries(feature_test PRIVATE xsens_mvn_client GTest::gtest Threads::Threads)
    target_link_libraries(performance_test PRIVATE xsens_mvn_client GTest::gtest Threads::Threads)

    foreach(test unit_test feature_test performance_test)
        target_apply_compiler_options(${test})
        target_enable_sanitizer(${test})
    endforeach()
endif()

# --- install: other packages use find_package(xsens_mvn_client) ---

install(TARGETS xsens_mvn_client EXPORT xsens_mvn_clientTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/xsens_mvn_client DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT xsens_mvn_clientTargets
    NAMESPACE xsens_mvn_client::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/xsens_mvn_client
)
configure_package_config_file(
    cmake/xsens_mvn_clientConfig.cmake.in xsens_mvn_clientConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/xsens_mvn_client
)
write_basic_package_version_file(xsens_mvn_clientConfigVersion.cmake COMPATIBILITY SameMajorVersion)
install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/xsens_mvn_clientConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/xsens_mvn_clientConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/xsens_mvn_client
)
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/xsens_mvn_client)
