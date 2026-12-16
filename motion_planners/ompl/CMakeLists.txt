find_package(ompl REQUIRED)

# EIT* was added in OMPL 1.7.0. The check is separate from find_package because OMPL's version file only accepts a
# requested version of the same major version, so find_package(ompl 1.7) would reject OMPL 2.
set(OMPL_MIN_VERSION 1.7.0)
if(ompl_VERSION VERSION_LESS OMPL_MIN_VERSION)
  message(FATAL_ERROR "OMPL >= ${OMPL_MIN_VERSION} is required, found ${ompl_VERSION} in ${ompl_DIR}. "
                      "On Ubuntu, install ros-humble-ompl (jammy) or ros-jazzy-ompl (noble) and source its setup.bash.")
endif()

link_directories(BEFORE ${OMPL_LIBRARY_DIRS})

# OMPL Freespace Planning Interface
set(OMPL_SRC
    src/profile/ompl_profile.cpp
    src/profile/ompl_real_vector_move_profile.cpp
    src/collision_cost_objective.cpp
    src/compound_state_validator.cpp
    src/continuous_motion_validator.cpp
    src/discrete_motion_validator.cpp
    src/ompl_motion_planner.cpp
    src/ompl_planner_configurator.cpp
    src/ompl_solver_config.cpp
    src/planner_validator_compatibility.cpp
    src/state_collision_validator.cpp
    src/utils.cpp
    src/weighted_real_vector_state_sampler.cpp)

message(AUTHOR_WARNING "OMPL INCLUDE DIRS: ${OMPL_INCLUDE_DIRS}")
add_library(motion_planners_ompl ${OMPL_SRC})
add_library(tesseract::motion_planners_ompl ALIAS motion_planners_ompl)
if(NOT WIN32 AND NOT APPLE)
  # Compile the cereal polymorphic-type registration. On Windows and macOS it is registered in the header instead.
  target_sources(motion_planners_ompl PRIVATE src/cereal_serialization.cpp)
endif()
set_target_properties(motion_planners_ompl PROPERTIES OUTPUT_NAME tesseract_motion_planners_ompl)
target_link_libraries(
  motion_planners_ompl
  PUBLIC tesseract::motion_planners
         tesseract::motion_planners_simple
         ${OMPL_LIBRARIES}
         Boost::boost
         cereal::cereal
         ${CMAKE_THREAD_LIBS_INIT})
target_compile_options(motion_planners_ompl PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(motion_planners_ompl PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(motion_planners_ompl PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PRIVATE})
target_compile_definitions(motion_planners_ompl PUBLIC ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(motion_planners_ompl ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(motion_planners_ompl PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  motion_planners_ompl
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
target_include_directories(motion_planners_ompl PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                                                       "$<INSTALL_INTERFACE:include>")
target_include_directories(motion_planners_ompl SYSTEM PUBLIC ${OMPL_INCLUDE_DIRS})
if(OMPL_VERSION VERSION_LESS "1.4.0")
  target_compile_definitions(motion_planners_ompl PUBLIC OMPL_LESS_1_4_0=ON)
endif()

# The ROS OMPL packages install outside the default library search path, so the installed library must record it
set(OMPL_LINUX_DEPENDS "libompl-dev")
if(ompl_DIR MATCHES "^/opt/ros/([a-z]+)/")
  set(OMPL_LINUX_DEPENDS "ros-${CMAKE_MATCH_1}-ompl")
  set_target_properties(motion_planners_ompl PROPERTIES INSTALL_RPATH_USE_LINK_PATH ON)
endif()

# Mark cpp header files for installation
install(DIRECTORY include/tesseract DESTINATION include COMPONENT motion_planners_ompl)

# Testing
if(TESSERACT_ENABLE_TESTING)
  add_subdirectory(test)
endif()

# Configure Components
configure_component(
  COMPONENT motion_planners_ompl
  NAMESPACE tesseract
  TARGETS motion_planners_ompl
  DEPENDENCIES "tesseract_planning COMPONENTS motion_planners motion_planners_simple" ompl cereal)

if(TESSERACT_PACKAGE)
  cpack_component(
    COMPONENT motion_planners_ompl
    VERSION ${pkg_extracted_version}
    DESCRIPTION "Tesseract motion planners ompl components"
    COMPONENT_DEPENDS motion_planners motion_planners_simple
    LINUX_DEPENDS ${OMPL_LINUX_DEPENDS}
    WINDOWS_DEPENDS "ompl")
endif()
