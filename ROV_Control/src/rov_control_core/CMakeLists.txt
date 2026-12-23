cmake_minimum_required(VERSION 3.16)
project(rov_control_core VERSION 0.1.0 LANGUAGES CXX)

# 数学核心只有 C++/Eigen 依赖，不包含 ROS 消息和节点。
# 默认 ON：由 colcon 调用，通过 ament 安装并导出给后续 ROS 包使用。
# 设为 OFF：直接用 cmake 编译同一份源码，便于独立理解、测试算法。
option(ROV_CORE_WITH_AMENT "Package the library with ROS 2 ament" ON)
if(ROV_CORE_WITH_AMENT)
  find_package(ament_cmake REQUIRED)
endif()
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# 规划、水平跟踪和非线性预测编译成同一个库；头文件中的类声明供调用方包含。
# 带命名空间的别名使依赖关系明确：调用方链接 rov_control_core::rov_control_core。
add_library(${PROJECT_NAME}
  src/planning/workspace_bounds.cpp
  src/planning/line_path.cpp
  src/planning/quintic_trajectory.cpp
  src/planning/spline_reference.cpp
  src/planning/timed_reference.cpp
  src/tracking/planar_tracker.cpp
  src/tracking/hippo_allocator.cpp
  src/tracking/auv2_allocator.cpp
  src/prediction/hippo_dynamics.cpp
  src/prediction/rk4_predictor.cpp
)
add_library(rov_control_core::rov_control_core ALIAS ${PROJECT_NAME})
# std::optional、std::clamp 等需要 C++17；不使用编译器私有语言扩展。
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_EXTENSIONS OFF)
# 构建阶段从源码 include/ 找头文件，安装后从安装目录的 include/ 查找。
# PUBLIC 表示库自身与链接本库的调用方都需要这些头文件和 Eigen。
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # 提示隐式转换、变量遮蔽等问题，避免数学代码中难以察觉的类型错误。
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

# YAML 只属于独立示例，核心库仍只链接 Eigen。
option(ROV_CORE_BUILD_PREDICTION_DEMO "Build the YAML/CSV prediction example" ON)
if(ROV_CORE_BUILD_PREDICTION_DEMO)
  find_package(yaml-cpp REQUIRED)
  add_executable(auv2_allocation_demo examples/auv2_allocation_demo.cpp)
  target_link_libraries(auv2_allocation_demo PRIVATE ${PROJECT_NAME} yaml-cpp)
  add_executable(hippo_prediction_demo examples/hippo_prediction_demo.cpp)
  target_link_libraries(hippo_prediction_demo PRIVATE ${PROJECT_NAME} yaml-cpp)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(hippo_prediction_demo PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
  endif()
endif()

# CTest 负责运行测试程序；GoogleTest 负责程序内部的用例。
# 八桨配置由独立演示工具读取，数学库保持纯 Eigen。
include(CTest)
option(ROV_CORE_BUILD_NMPC "Build the standalone CasADi/IPOPT nonlinear controller" OFF)
if(ROV_CORE_BUILD_NMPC)
  find_package(casadi 3.7.2 EXACT CONFIG REQUIRED)
  find_package(yaml-cpp REQUIRED)
  add_library(rov_control_nmpc
    src/nmpc/nmpc_problem.cpp
    src/nmpc/ipopt_backend.cpp
    src/nmpc/nonlinear_mpc.cpp)
  target_sources(rov_control_nmpc PRIVATE src/nmpc/execution_timing.cpp)
  target_link_libraries(rov_control_nmpc PUBLIC ${PROJECT_NAME} casadi::casadi)
  add_executable(hippo_nmpc_demo examples/hippo_nmpc_demo.cpp)
  target_link_libraries(hippo_nmpc_demo PRIVATE rov_control_nmpc yaml-cpp)
  # CasADi可以位于用户前缀。安装程序保留已解析库目录，避免build能运行而install找不到库。
  set_target_properties(hippo_nmpc_demo PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    add_executable(test_hippo_nmpc test/test_hippo_nmpc.cpp)
    target_link_libraries(test_hippo_nmpc PRIVATE rov_control_nmpc GTest::gtest_main)
    add_test(NAME hippo_nmpc COMMAND test_hippo_nmpc)
    # JIT源码/对象只写测试专用cwd。按README从/tmp/rov-nmpc-*构建，结束删除整次目录。
    set(ROV_NMPC_TEST_WORKDIR "${CMAKE_CURRENT_BINARY_DIR}/nmpc_runtime" CACHE PATH
      "Dedicated JIT test directory under /tmp/rov-nmpc-*")
    file(MAKE_DIRECTORY "${ROV_NMPC_TEST_WORKDIR}")
    set_tests_properties(hippo_nmpc PROPERTIES WORKING_DIRECTORY "${ROV_NMPC_TEST_WORKDIR}"
      TIMEOUT 180 ENVIRONMENT "OPENBLAS_NUM_THREADS=1;OMP_NUM_THREADS=1")
    add_executable(test_nmpc_execution test/test_nmpc_execution.cpp)
    target_link_libraries(test_nmpc_execution PRIVATE rov_control_nmpc GTest::gtest_main)
    add_test(NAME nmpc_execution COMMAND test_nmpc_execution)
  endif()
endif()
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_path_trajectory test/test_path_trajectory.cpp)
  target_link_libraries(test_path_trajectory PRIVATE ${PROJECT_NAME} GTest::gtest_main)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_path_trajectory PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  # 保存 XML，供 colcon test-result 展示每个用例的通过/失败结果。
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}")
  add_test(NAME path_trajectory COMMAND test_path_trajectory
    "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/path_trajectory.xml")
  find_package(yaml-cpp REQUIRED)
  add_executable(test_auv2_allocator test/test_auv2_allocator.cpp)
  target_link_libraries(test_auv2_allocator PRIVATE ${PROJECT_NAME} GTest::gtest_main yaml-cpp)
  target_compile_definitions(test_auv2_allocator PRIVATE
    AUV2_DRAWING="${CMAKE_CURRENT_SOURCE_DIR}/../rov_bringup/config/auv2_thrusters.yaml")
  add_test(NAME auv2_allocator COMMAND test_auv2_allocator
    "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/auv2_allocator.xml")
  add_executable(test_planar_tracking test/test_planar_tracking.cpp)
  target_link_libraries(test_planar_tracking PRIVATE ${PROJECT_NAME} GTest::gtest_main)
  add_test(NAME planar_tracking COMMAND test_planar_tracking
    "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/planar_tracking.xml")
  foreach(prediction_test hippo_dynamics hippo_prediction)
    add_executable(test_${prediction_test} test/test_${prediction_test}.cpp)
    target_link_libraries(test_${prediction_test} PRIVATE ${PROJECT_NAME} GTest::gtest_main)
    add_test(NAME ${prediction_test} COMMAND test_${prediction_test}
      "--gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/${prediction_test}.xml")
  endforeach()
endif()

if(ROV_CORE_WITH_AMENT)
  # 导出库、头文件及 Eigen 依赖，后续包 find_package(rov_control_core) 后即可链接。
  install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include PATTERN "nmpc" EXCLUDE)
  if(ROV_CORE_BUILD_NMPC)
    install(TARGETS rov_control_nmpc EXPORT export_${PROJECT_NAME}
      ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    install(TARGETS hippo_nmpc_demo RUNTIME DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY include/rov_control_core/nmpc DESTINATION include/rov_control_core)
    ament_export_dependencies(casadi)
  endif()
  if(ROV_CORE_BUILD_PREDICTION_DEMO)
    install(TARGETS hippo_prediction_demo auv2_allocation_demo RUNTIME DESTINATION lib/${PROJECT_NAME})
  endif()
  if(ROV_CORE_BUILD_PREDICTION_DEMO OR ROV_CORE_BUILD_NMPC)
    install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
  endif()
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3)
  ament_package()
endif()
