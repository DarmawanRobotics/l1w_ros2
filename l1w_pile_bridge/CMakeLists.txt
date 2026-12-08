cmake_minimum_required(VERSION 3.16)
project(l1w_pile_bridge VERSION 0.1.0 LANGUAGES CXX)

# The charging pile bridge of the L1W. Plain CMake (no ROS): it runs on the motion computer
# (RK3588S). Its protocol header is also used by l1w_driver on the Jetson.
#
#   cmake -S . -B build -DCHARGE_PILE_SDK_DIR=<xg_charge_pile_sdk>   # on the RK3588S
#   cmake -S . -B build                                              # anywhere: tests, --fake
#
# The vendor's pile SDK (charge_pile_xg_lib, xg_charge_pile_sdk) is not part of this
# repository; without CHARGE_PILE_SDK_DIR the bridge runs only its simulated pile (--fake).

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(GNUInstallDirs)

set(CHARGE_PILE_SDK_DIR "" CACHE PATH "Unzipped xg_charge_pile_sdk of the vendor's charge_pile_xg_lib")
option(BUILD_TESTING "Build the unit tests" ON)

set(own_warnings -Wall -Wextra -Wpedantic)

# protocol and bridge logic: headers only, no vendor code
add_library(l1w_pile_protocol INTERFACE)
add_library(l1w_pile_bridge::l1w_pile_protocol ALIAS l1w_pile_protocol)
target_include_directories(l1w_pile_protocol INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

find_package(Threads REQUIRED)
add_executable(l1w_pile_bridge src/main.cpp)
target_compile_options(l1w_pile_bridge PRIVATE ${own_warnings})
target_link_libraries(l1w_pile_bridge PRIVATE l1w_pile_protocol Threads::Threads)

if(CHARGE_PILE_SDK_DIR)
  set(sdk_sources
    ${CHARGE_PILE_SDK_DIR}/serial.cpp
    ${CHARGE_PILE_SDK_DIR}/mod.cpp
    ${CHARGE_PILE_SDK_DIR}/mavlink_wrapp.cpp)
  foreach(f ${sdk_sources} ${CHARGE_PILE_SDK_DIR}/charge_pile.hpp)
    if(NOT EXISTS ${f})
      message(FATAL_ERROR "CHARGE_PILE_SDK_DIR=${CHARGE_PILE_SDK_DIR}: ${f} missing "
        "(point it at the unzipped xg_charge_pile_sdk of charge_pile_xg_lib_v1.0.3b)")
    endif()
  endforeach()
  add_library(charge_pile_sdk STATIC ${sdk_sources})
  target_include_directories(charge_pile_sdk PUBLIC
    ${CHARGE_PILE_SDK_DIR} ${CHARGE_PILE_SDK_DIR}/inc ${CHARGE_PILE_SDK_DIR}/mavlink/robot_mcu)
  target_compile_options(charge_pile_sdk PRIVATE -w)  # vendor code, as it is
  target_link_libraries(charge_pile_sdk PUBLIC Threads::Threads)
  target_sources(l1w_pile_bridge PRIVATE src/vendor_backend.cpp)
  target_link_libraries(l1w_pile_bridge PRIVATE charge_pile_sdk)
  message(STATUS "l1w_pile_bridge: with the pile SDK in ${CHARGE_PILE_SDK_DIR}")
else()
  target_sources(l1w_pile_bridge PRIVATE src/no_vendor_backend.cpp)
  message(STATUS "l1w_pile_bridge: no CHARGE_PILE_SDK_DIR, simulated pile only (--fake)")
endif()

install(TARGETS l1w_pile_bridge DESTINATION ${CMAKE_INSTALL_BINDIR})
install(TARGETS l1w_pile_protocol EXPORT l1w_pile_bridgeTargets)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT l1w_pile_bridgeTargets NAMESPACE l1w_pile_bridge::
  DESTINATION ${CMAKE_INSTALL_DATADIR}/l1w_pile_bridge/cmake)
install(FILES cmake/l1w_pile_bridgeConfig.cmake
  DESTINATION ${CMAKE_INSTALL_DATADIR}/l1w_pile_bridge/cmake)
install(FILES systemd/l1w-pile-bridge.service package.xml
  DESTINATION ${CMAKE_INSTALL_DATADIR}/l1w_pile_bridge)

if(BUILD_TESTING)
  find_package(GTest)
  if(GTest_FOUND)
    enable_testing()
    add_executable(test_pile_bridge test/test_protocol.cpp test/test_bridge_core.cpp)
    target_compile_options(test_pile_bridge PRIVATE ${own_warnings})
    target_link_libraries(test_pile_bridge PRIVATE l1w_pile_protocol GTest::gtest GTest::gtest_main
      Threads::Threads)
    add_test(NAME test_pile_bridge COMMAND test_pile_bridge
      --gtest_output=xml:${CMAKE_BINARY_DIR}/test_results/l1w_pile_bridge/test_pile_bridge.gtest.xml)
  else()
    message(STATUS "l1w_pile_bridge: GTest not found, no unit tests")
  endif()
endif()
