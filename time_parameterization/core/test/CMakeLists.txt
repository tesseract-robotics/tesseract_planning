add_executable(time_parameterization_core_tests time_parameterization_core_tests.cpp)
target_link_libraries(time_parameterization_core_tests PRIVATE GTest::GTest GTest::Main time_parameterization)
target_compile_options(time_parameterization_core_tests PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(time_parameterization_core_tests PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_clang_tidy(time_parameterization_core_tests ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(time_parameterization_core_tests PRIVATE VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  time_parameterization_core_tests
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(time_parameterization_core_tests)
add_dependencies(time_parameterization_core_tests time_parameterization)

add_executable(time_parameterization_execution_contract_tests execution_contract_tests.cpp)
target_link_libraries(time_parameterization_execution_contract_tests PRIVATE GTest::GTest GTest::Main
                                                                             time_parameterization)
target_compile_options(time_parameterization_execution_contract_tests PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(time_parameterization_execution_contract_tests PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_clang_tidy(time_parameterization_execution_contract_tests ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(time_parameterization_execution_contract_tests PRIVATE VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  time_parameterization_execution_contract_tests
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(time_parameterization_execution_contract_tests)
add_dependencies(time_parameterization_execution_contract_tests time_parameterization)
