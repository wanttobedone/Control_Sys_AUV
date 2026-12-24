cmake_minimum_required(VERSION 3.16)
project(rov_auv2_manual VERSION 0.1.0 LANGUAGES CXX)

# 本程序只能在用户态收发诊断信息。无 ROS、PX4、串口和电调依赖。
include(CTest)
add_library(auv2_manual_core src/manual.cpp)
target_include_directories(auv2_manual_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(auv2_manual_core PUBLIC cxx_std_17)
add_executable(auv2_manual_echo src/main.cpp)
target_link_libraries(auv2_manual_echo PRIVATE auv2_manual_core)
foreach(target auv2_manual_core auv2_manual_echo)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endforeach()
install(TARGETS auv2_manual_echo RUNTIME DESTINATION bin)
install(TARGETS auv2_manual_core EXPORT manualTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT manualTargets NAMESPACE rov_auv2_manual::
  FILE rov_auv2_manualConfig.cmake DESTINATION share/rov_auv2_manual/cmake)

if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_manual test/test_manual.cpp)
  target_link_libraries(test_manual PRIVATE auv2_manual_core GTest::gtest_main)
  add_test(NAME manual_core COMMAND test_manual)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME manual_network COMMAND ${Python3_EXECUTABLE} -B
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_network.py $<TARGET_FILE:auv2_manual_echo>)
  set_tests_properties(manual_network PROPERTIES TIMEOUT 30)
endif()
