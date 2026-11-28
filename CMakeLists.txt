cmake_minimum_required(VERSION 3.22)

# Project properties
set(PROJECT_NAMESPACE loco-3d)
set(PROJECT_NAME crocoddyl-toml)
set(PROJECT_DESCRIPTION
    "Optimal control problem descriptions in TOML for crocoddyl"
)
set(PROJECT_URL https://github.com/${PROJECT_NAMESPACE}/${PROJECT_NAME})

# Project options
option(BUILD_PYTHON_INTERFACE "Build the python binding" OFF)
option(BUILD_SHARED_LIBS "Build using shared libraries" ON)

# Project configuration
set(PROJECT_USE_CMAKE_EXPORT TRUE)
set(CUSTOM_HEADER_DIR ${PROJECT_NAME})

# JRL-cmakemodule setup
find_package(jrl-cmakemodules REQUIRED CONFIG)
get_property(
    JRL_CMAKE_MODULES
    TARGET jrl-cmakemodules::jrl-cmakemodules
    PROPERTY INTERFACE_INCLUDE_DIRECTORIES
)
include("${JRL_CMAKE_MODULES}/base.cmake")

# Project definition
compute_project_args(PROJECT_ARGS LANGUAGES CXX)
project(${PROJECT_NAME} ${PROJECT_ARGS})
check_minimal_cxx_standard(17 ENFORCE)

# Project dependencies. The minimums are the oldest versions found on NixOS and
# on Ubuntu 22.04, 24.04 and 26.04.
# crocoddyl's installed config links OpenMP without looking it up.
find_package(OpenMP COMPONENTS CXX)
add_project_dependency(Eigen3 3.4 REQUIRED)
add_project_dependency(pinocchio 4.1.0 REQUIRED)
add_project_dependency(crocoddyl 3.2.0 REQUIRED)
add_project_dependency(tomlplusplus 3.4.0 REQUIRED)

# The code generator needs Python 3 at build time, standard library only.
find_package(Python3 3.8 REQUIRED COMPONENTS Interpreter)
include(cmake/crocoddyl_toml_add_types.cmake)

# Main Library
set(${PROJECT_NAME}_HEADERS
    include/${PROJECT_NAME}/build.hpp
    include/${PROJECT_NAME}/detail/parse.hpp
    include/${PROJECT_NAME}/document.hpp
    include/${PROJECT_NAME}/errors.hpp
    include/${PROJECT_NAME}/spec.hpp
    include/${PROJECT_NAME}/version.hpp
)

# The build functions of the built-in types: one file per family, so that
# each translation unit includes only its part of crocoddyl.
set(${PROJECT_NAME}_SOURCES
    src/build.cpp
    src/build/activation.cpp
    src/build/actuation.cpp
    src/build/constraint.cpp
    src/build/dynamics.cpp
    src/build/integrator.cpp
    src/build/residual.cpp
    src/document.cpp
    src/parse.cpp
    src/toml_impl.cpp
    src/version.cpp
)

add_library(
    ${PROJECT_NAME}
    ${${PROJECT_NAME}_SOURCES}
    ${${PROJECT_NAME}_HEADERS}
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
target_include_directories(
    ${PROJECT_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# crocoddyl's ActuationModelFloatingBase has members only without NDEBUG
# (crocoddyl/multibody/actuations/floating-base.hpp), and an extern template:
# a debug build that creates one from a release crocoddyl gets the library's
# constructor, our destructor, and crashes. Create it as the library sees it.
set_source_files_properties(
    src/build/actuation.cpp
    PROPERTIES COMPILE_DEFINITIONS NDEBUG
)
# toml++ is compiled once, in src/toml_impl.cpp, so that no other translation
# unit pays for it. Users of the library must see the same setting.
target_compile_definitions(${PROJECT_NAME} PUBLIC TOML_HEADER_ONLY=0)
target_link_libraries(
    ${PROJECT_NAME}
    PUBLIC
        Eigen3::Eigen
        pinocchio::pinocchio
        crocoddyl::crocoddyl
        tomlplusplus::tomlplusplus
)

# The file structure, then the built-in types: one schema file each, from
# which the build generates the structs, parsers and editor schema.
_crocoddyl_toml_add_schemas(${PROJECT_NAME} ""
    schemas/constraint.schema.json
    schemas/cost.schema.json
    schemas/model.schema.json
    schemas/problem.schema.json
    schemas/problem_node.schema.json
)
crocoddyl_toml_add_types(${PROJECT_NAME} FAMILY dynamics SCHEMAS
    schemas/dynamics/free_fwd.schema.json
)
crocoddyl_toml_add_types(${PROJECT_NAME} FAMILY integrator SCHEMAS
    schemas/integrator/euler.schema.json
)
crocoddyl_toml_add_types(${PROJECT_NAME} FAMILY actuation SCHEMAS
    schemas/actuation/floating_base.schema.json
    schemas/actuation/full.schema.json
)
crocoddyl_toml_add_types(${PROJECT_NAME} FAMILY residual SCHEMAS
    schemas/residual/control.schema.json
    schemas/residual/control_grav.schema.json
    schemas/residual/frame_placement.schema.json
    schemas/residual/frame_rotation.schema.json
    schemas/residual/frame_translation.schema.json
    schemas/residual/frame_velocity.schema.json
    schemas/residual/state.schema.json
)
crocoddyl_toml_add_types(${PROJECT_NAME} FAMILY activation SCHEMAS
    schemas/activation/quad.schema.json
    schemas/activation/weighted_quad.schema.json
)
crocoddyl_toml_add_types(${PROJECT_NAME} FAMILY constraint SCHEMAS
    schemas/constraint/control_limit.schema.json
    schemas/constraint/residual.schema.json
)
get_target_property(
    CROCODDYL_TOML_GENERATED_DIR
    ${PROJECT_NAME}
    CROCODDYL_TOML_GENERATED_DIR
)
get_target_property(
    CROCODDYL_TOML_EDITOR_SCHEMA
    ${PROJECT_NAME}
    CROCODDYL_TOML_EDITOR_SCHEMA
)

# Downstream projects find crocoddyl_toml_add_types and the built-in schemas
# (for their editor schema) through the package configuration.
set(CROCODDYL_TOML_SCHEMA_DIR ${PROJECT_SOURCE_DIR}/schemas)
set(PACKAGE_EXTRA_MACROS
    "set(CROCODDYL_TOML_SCHEMA_DIR \"\${PACKAGE_PREFIX_DIR}/${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/schemas\")
include(\"\${CMAKE_CURRENT_LIST_DIR}/crocoddyl_toml_add_types.cmake\")"
)

# Python bindings: reserved, there are none yet.
if(BUILD_PYTHON_INTERFACE)
    message(FATAL_ERROR "BUILD_PYTHON_INTERFACE: no Python bindings yet")
endif()

# Unit tests
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()

# Installation
install(
    TARGETS ${PROJECT_NAME}
    EXPORT ${TARGETS_EXPORT_NAME}
    DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(
    DIRECTORY ${CROCODDYL_TOML_GENERATED_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(
    FILES ${CROCODDYL_TOML_EDITOR_SCHEMA}
    DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}
)
install(
    DIRECTORY schemas/
    DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/schemas
)
install(
    FILES cmake/crocoddyl_toml_add_types.cmake cmake/crocoddyl_toml_generate.py
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
)
