macro(add_gtest test_name test_file)
  add_executable(${test_name} ${test_file})
  target_link_libraries(${test_name} PRIVATE GTest::GTest GTest::Main motion_planners)
  target_compile_options(${test_name} PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE} ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
  target_compile_definitions(${test_name} PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
  target_clang_tidy(${test_name} ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
  target_cxx_version(${test_name} PRIVATE VERSION ${TESSERACT_CXX_VERSION})
  target_code_coverage(
    ${test_name}
    PRIVATE
    ALL
    EXCLUDE ${COVERAGE_EXCLUDE}
    ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
  add_gtest_discover_tests(${test_name})
  add_dependencies(${test_name} motion_planners)
endmacro()

add_gtest(motion_planners_core_planner_unit planner_unit.cpp)
add_gtest(motion_planners_core_contact_check_program_unit contact_check_program_unit.cpp)
add_gtest(motion_planners_core_contact_check_program_adapter_unit contact_check_program_adapter_unit.cpp)
add_gtest(motion_planners_core_planner_utils_unit planner_utils_unit.cpp)
