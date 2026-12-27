add_executable(time_parameterization_toppra_tests toppra_parameterization_tests.cpp)
target_link_libraries(time_parameterization_toppra_tests PRIVATE GTest::GTest GTest::Main time_parameterization_toppra)
target_compile_options(time_parameterization_toppra_tests PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(time_parameterization_toppra_tests PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_clang_tidy(time_parameterization_toppra_tests ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(time_parameterization_toppra_tests PRIVATE VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  time_parameterization_toppra_tests
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(time_parameterization_toppra_tests)
add_dependencies(time_parameterization_toppra_tests time_parameterization_toppra)

# The UR10 of example-robot-data: a real arm with published inertias and torque limits
find_package(example-robot-data REQUIRED)
add_executable(time_parameterization_toppra_torque_limits_tests torque_limits_tests.cpp)
target_link_libraries(
  time_parameterization_toppra_torque_limits_tests
  PRIVATE GTest::GTest
          time_parameterization_toppra
          pinocchio::pinocchio
          example-robot-data::example-robot-data)
target_compile_options(time_parameterization_toppra_torque_limits_tests PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(time_parameterization_toppra_torque_limits_tests PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_clang_tidy(time_parameterization_toppra_torque_limits_tests ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(time_parameterization_toppra_torque_limits_tests PRIVATE VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  time_parameterization_toppra_torque_limits_tests
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(time_parameterization_toppra_torque_limits_tests)
add_dependencies(time_parameterization_toppra_torque_limits_tests time_parameterization_toppra)
