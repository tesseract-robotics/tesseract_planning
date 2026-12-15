# Ruckig is built here and linked statically with hidden symbols, so this library neither depends on nor clashes with
# another Ruckig in the same process (ROS distributions ship an older one under the same unversioned SONAME). Nothing
# installs Ruckig, so this library must be shared.
if(NOT BUILD_SHARED_LIBS)
  message(
    FATAL_ERROR "time_parameterization_ruckig embeds Ruckig and needs BUILD_SHARED_LIBS; set TESSERACT_BUILD_RUCKIG=OFF"
  )
endif()
set(RUCKIG_VERSION "0.15.3")
set(RUCKIG_SHA256 "949c8b0b3227cf3f71a9750126b2952ba3a7af43e3be85505a853ebd17671166")
set(TESSERACT_RUCKIG_ARCHIVE ""
    CACHE STRING
          "Ruckig source archive (URL or local path) to use instead of the GitHub release, e.g. to build offline")
if(TESSERACT_RUCKIG_ARCHIVE)
  set(RUCKIG_URL ${TESSERACT_RUCKIG_ARCHIVE})
else()
  set(RUCKIG_URL "https://github.com/pantor/ruckig/archive/refs/tags/v${RUCKIG_VERSION}.tar.gz")
endif()

# Two upstream fixes that no C++17 release carries, and one for step 1 writing past its profile arrays. Drop or rebase
# them when the version changes.
set(RUCKIG_PATCHES
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/0001-step1-improve-stability.patch"
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/0002-fix-out-of-bound-iterator-in-position_second-velocity_third.patch"
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/0003-merge-duplicate-profiles-when-step-1-runs-out-of-room.patch")

find_package(Git REQUIRED)
include(ExternalProject)

set(RUCKIG_PREFIX "${CMAKE_CURRENT_BINARY_DIR}/ruckig")
set(RUCKIG_SOURCE_DIR "${RUCKIG_PREFIX}/src/ruckig")
set(RUCKIG_INSTALL_DIR "${RUCKIG_PREFIX}/install")
set(RUCKIG_LIBRARY "${RUCKIG_INSTALL_DIR}/lib/${CMAKE_STATIC_LIBRARY_PREFIX}ruckig${CMAKE_STATIC_LIBRARY_SUFFIX}")

if(CMAKE_BUILD_TYPE)
  set(RUCKIG_BUILD_TYPE ${CMAKE_BUILD_TYPE})
else()
  set(RUCKIG_BUILD_TYPE Release)
endif()

# Forward the toolchain settings that are set, so Ruckig is compiled like this library
set(RUCKIG_FORWARDED_ARGS)
foreach(
  var
  CMAKE_CXX_COMPILER
  CMAKE_CXX_COMPILER_LAUNCHER
  CMAKE_CXX_FLAGS
  CMAKE_MSVC_RUNTIME_LIBRARY
  CMAKE_OSX_ARCHITECTURES
  CMAKE_OSX_DEPLOYMENT_TARGET
  CMAKE_OSX_SYSROOT
  CMAKE_TOOLCHAIN_FILE)
  set(value "${${var}}")
  if(value)
    string(
      REPLACE ";"
              "|"
              value
              "${value}")
    list(APPEND RUCKIG_FORWARDED_ARGS "-D${var}:STRING=${value}")
  endif()
endforeach()

set(RUCKIG_DOWNLOAD_ARGS)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
  set(RUCKIG_DOWNLOAD_ARGS DOWNLOAD_EXTRACT_TIMESTAMP FALSE)
endif()

ExternalProject_Add(
  ruckig_external
  URL ${RUCKIG_URL}
  URL_HASH SHA256=${RUCKIG_SHA256}
  ${RUCKIG_DOWNLOAD_ARGS}
  PREFIX ${RUCKIG_PREFIX}
  SOURCE_DIR ${RUCKIG_SOURCE_DIR}
  INSTALL_DIR ${RUCKIG_INSTALL_DIR}
  LIST_SEPARATOR |
  # Limit git's repository search to the source directory: inside an enclosing work tree (a build directory within a
  # clone), git apply resolves paths against that work tree and skips the patch without failing.
  PATCH_COMMAND ${CMAKE_COMMAND} -E env "GIT_CEILING_DIRECTORIES=${RUCKIG_PREFIX}/src" ${GIT_EXECUTABLE} apply --verbose
                ${RUCKIG_PATCHES}
  CMAKE_CACHE_ARGS
    -DCMAKE_INSTALL_PREFIX:PATH=<INSTALL_DIR>
    -DCMAKE_INSTALL_LIBDIR:STRING=lib
    -DCMAKE_BUILD_TYPE:STRING=${RUCKIG_BUILD_TYPE}
    ${RUCKIG_FORWARDED_ARGS}
    -DBUILD_SHARED_LIBS:BOOL=OFF
    -DCMAKE_POSITION_INDEPENDENT_CODE:BOOL=ON
    -DCMAKE_CXX_VISIBILITY_PRESET:STRING=hidden
    -DCMAKE_VISIBILITY_INLINES_HIDDEN:BOOL=ON
    -DBUILD_CLOUD_CLIENT:BOOL=OFF
    -DBUILD_EXAMPLES:BOOL=OFF
    -DBUILD_TESTS:BOOL=OFF
  BUILD_BYPRODUCTS ${RUCKIG_LIBRARY})
# Re-extract and re-patch when a patch or the patch list changes; patching an already patched tree fails
string(
  REPLACE ";"
          "\n"
          RUCKIG_PATCH_LIST
          "${RUCKIG_PATCHES}")
file(WRITE "${RUCKIG_PREFIX}/patches.txt.in" "${RUCKIG_PATCH_LIST}\n")
configure_file("${RUCKIG_PREFIX}/patches.txt.in" "${RUCKIG_PREFIX}/patches.txt" COPYONLY)
ExternalProject_Add_StepDependencies(
  ruckig_external
  download
  ${RUCKIG_PATCHES}
  "${RUCKIG_PREFIX}/patches.txt")

# Consumers add RUCKIG_INCLUDE_DIR with SYSTEM BEFORE: a dependency's include directory may hold another Ruckig's
# headers (ROS installs 0.9.2 into /opt/ros/<distro>/include), and compiling against those corrupts memory.
set(RUCKIG_INCLUDE_DIR "${RUCKIG_INSTALL_DIR}/include")
add_library(ruckig_static STATIC IMPORTED)
set_target_properties(ruckig_static PROPERTIES IMPORTED_LOCATION ${RUCKIG_LIBRARY})
add_dependencies(ruckig_static ruckig_external)

add_library(time_parameterization_ruckig src/ruckig_trajectory_smoothing.cpp
                                         src/ruckig_trajectory_smoothing_profiles.cpp)
add_library(tesseract::time_parameterization_ruckig ALIAS time_parameterization_ruckig)
if(NOT WIN32 AND NOT APPLE)
  # Compile the cereal polymorphic-type registration. On Windows and macOS it is registered in the header instead.
  target_sources(time_parameterization_ruckig PRIVATE src/cereal_serialization.cpp)
endif()
set_target_properties(time_parameterization_ruckig PROPERTIES OUTPUT_NAME tesseract_time_parameterization_ruckig)
target_link_libraries(time_parameterization_ruckig PUBLIC tesseract::time_parameterization cereal::cereal
                      PRIVATE ruckig_static)
target_include_directories(time_parameterization_ruckig PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                                                               "$<INSTALL_INTERFACE:include>")
target_include_directories(time_parameterization_ruckig SYSTEM BEFORE PRIVATE "${RUCKIG_INCLUDE_DIR}")
target_compile_options(time_parameterization_ruckig PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE})
target_compile_options(time_parameterization_ruckig PUBLIC ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(time_parameterization_ruckig PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PRIVATE})
target_compile_definitions(time_parameterization_ruckig PUBLIC ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(time_parameterization_ruckig ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(time_parameterization_ruckig PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  time_parameterization_ruckig
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})

install(DIRECTORY include/tesseract DESTINATION include COMPONENT time_parameterization_ruckig)
install(FILES "${RUCKIG_SOURCE_DIR}/LICENSE" DESTINATION share/${PROJECT_NAME}/licenses/ruckig
        COMPONENT time_parameterization_ruckig)

if(TESSERACT_ENABLE_TESTING)
  add_subdirectory(test)
endif()

configure_component(
  COMPONENT time_parameterization_ruckig
  NAMESPACE tesseract
  TARGETS time_parameterization_ruckig
  DEPENDENCIES "tesseract_planning COMPONENTS time_parameterization" cereal)

if(TESSERACT_PACKAGE)
  cpack_component(
    COMPONENT time_parameterization_ruckig
    VERSION ${pkg_extracted_version}
    DESCRIPTION "Tesseract time parameterization ruckig components"
    COMPONENT_DEPENDS time_parameterization)
endif()
