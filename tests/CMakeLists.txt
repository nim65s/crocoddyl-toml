find_package(doctest REQUIRED)

foreach(test version load parse_types registry)
    add_unit_test(${test} ${test}.cpp)
    target_link_libraries(
        ${test}
        PRIVATE ${PROJECT_NAME}::${PROJECT_NAME} doctest::doctest
    )
    target_compile_definitions(
        ${test}
        PRIVATE TEST_FILES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/files"
    )
endforeach()

# Building models, on example-robot-data's panda.
find_package(example-robot-data REQUIRED)
add_library(test_robot STATIC robot.cpp)
# As src/build/actuation.cpp, for ActuationModelFloatingBase.
set_source_files_properties(robot.cpp PROPERTIES COMPILE_DEFINITIONS NDEBUG)
target_link_libraries(
    test_robot
    PUBLIC
        ${PROJECT_NAME}::${PROJECT_NAME}
        example-robot-data::example-robot-data
)
foreach(test build build_types)
    add_unit_test(${test} ${test}.cpp)
    target_link_libraries(${test} PRIVATE test_robot doctest::doctest)
    target_compile_definitions(
        ${test}
        PRIVATE TEST_FILES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/files"
    )
endforeach()

# The generator alone, on sample schemas, and its determinism.
add_test(
    NAME generator
    COMMAND
        ${Python3_EXECUTABLE} -m unittest discover -v -s
        ${CMAKE_CURRENT_SOURCE_DIR}/generator
)

# crocoddyl_toml_add_types rejects a family that is not one of the fixed ones.
add_test(
    NAME cmake_rejects_unknown_family
    COMMAND
        ${CMAKE_COMMAND} -P
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/unknown_family.cmake
)
set_tests_properties(
    cmake_rejects_unknown_family
    PROPERTIES
        PASS_REGULAR_EXPRESSION
            "crocoddyl_toml_add_types: unknown family \"friction\""
)

# The editor schema accepts the test files and rejects an unknown key, as
# taplo (Even Better TOML) reads it.
find_program(TAPLO taplo)
if(TAPLO)
    set(schema "file://${CROCODDYL_TOML_EDITOR_SCHEMA}")
    add_test(
        NAME taplo_accepts_test_files
        COMMAND
            ${TAPLO} check --schema ${schema}
            ${CMAKE_CURRENT_SOURCE_DIR}/files/goal.toml
            ${CMAKE_CURRENT_SOURCE_DIR}/files/all_keys.toml
    )
    add_test(
        NAME taplo_rejects_unknown_key
        COMMAND
            ${TAPLO} check --schema ${schema}
            ${CMAKE_CURRENT_SOURCE_DIR}/files/unknown_key.toml
    )
    # Rejected at the misspelt key, not for another reason.
    set_tests_properties(
        taplo_rejects_unknown_key
        PROPERTIES PASS_REGULAR_EXPRESSION "unknown_key\\.toml:10:39"
    )
    # The lower bounds: weight, weights' items, count and dt, in this order.
    add_test(
        NAME taplo_rejects_below_minimum
        COMMAND
            ${TAPLO} check --schema ${schema}
            ${CMAKE_CURRENT_SOURCE_DIR}/files/below_minimum.toml
    )
    set_tests_properties(
        taplo_rejects_below_minimum
        PROPERTIES
            PASS_REGULAR_EXPRESSION
                "toml:10:10.*less than the minimum of 0.*toml:12:14.*toml:15:32.*less than the minimum of 1.*toml:15:40.*less than or equal to the minimum of 0"
    )
else()
    message(STATUS "taplo not found: the editor schema is not checked")
endif()
