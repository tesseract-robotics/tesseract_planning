find_package(toppra REQUIRED)

# The jerk-limited backend solves a sequence of quadratic programmes with PIQP, and is built only where it is found
find_package(piqp QUIET)
option(TESSERACT_BUILD_TOPPRA_JERK "Build the jerk-limited toppra time parameterization (needs PIQP)" ${piqp_FOUND})
message(STATUS "Jerk-limited toppra time parameterization: ${TESSERACT_BUILD_TOPPRA_JERK}")

add_library(time_parameterization_toppra src/toppra_parameterization.cpp src/toppra_parameterization_profiles.cpp)
add_library(tesseract::time_parameterization_toppra ALIAS time_parameterization_toppra)
if(NOT WIN32 AND NOT APPLE)
  # Compile the cereal polymorphic-type registration. On Windows and macOS it is registered in the header instead.
  target_sources(time_parameterization_toppra PRIVATE src/cereal_serialization.cpp)
endif()
set_target_properties(time_parameterization_toppra PROPERTIES OUTPUT_NAME tesseract_time_parameterization_toppra)
target_link_libraries(time_parameterization_toppra PUBLIC tesseract::time_parameterization cereal::cereal)
target_link_libraries(time_parameterization_toppra PRIVATE toppra::toppra Boost::boost)
if(TESSERACT_BUILD_TOPPRA_JERK)
  find_package(piqp REQUIRED)
  target_sources(time_parameterization_toppra PRIVATE src/jerk_sqp.cpp src/toppra_jerk_parameterization.cpp)
  target_link_libraries(time_parameterization_toppra PRIVATE piqp::piqp)
  target_compile_definitions(time_parameterization_toppra PUBLIC TESSERACT_TIME_PARAMETERIZATION_TOPPRA_JERK)
  set(TOPPRA_JERK_DEPENDENCY piqp)
else()
  set(TOPPRA_JERK_HEADER_EXCLUDE
      PATTERN
      "jerk_sqp.h"
      EXCLUDE
      PATTERN
      "toppra_jerk_parameterization.h"
      EXCLUDE)
endif()
target_include_directories(time_parameterization_toppra PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                                                               "$<INSTALL_INTERFACE:include>")
target_compile_options(time_parameterization_toppra PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(time_parameterization_toppra PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(time_parameterization_toppra PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PRIVATE})
target_compile_definitions(time_parameterization_toppra PUBLIC ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(time_parameterization_toppra ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(time_parameterization_toppra PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  time_parameterization_toppra
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})

install(
  DIRECTORY include/tesseract
  DESTINATION include
  COMPONENT time_parameterization_toppra
  ${TOPPRA_JERK_HEADER_EXCLUDE})

if(TESSERACT_ENABLE_TESTING)
  add_subdirectory(test)
endif()

configure_component(
  COMPONENT time_parameterization_toppra
  NAMESPACE tesseract
  TARGETS time_parameterization_toppra
  DEPENDENCIES
    "tesseract_planning COMPONENTS time_parameterization"
    cereal
    toppra
    ${TOPPRA_JERK_DEPENDENCY})

if(TESSERACT_PACKAGE)
  cpack_component(
    COMPONENT time_parameterization_toppra
    VERSION ${pkg_extracted_version}
    DESCRIPTION "Tesseract time parameterization toppra components"
    COMPONENT_DEPENDS time_parameterization)
endif()
