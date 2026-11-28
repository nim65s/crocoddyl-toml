# Run with cmake -P: crocoddyl_toml_add_types must stop on an unknown family.
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/crocoddyl_toml_add_types.cmake)
crocoddyl_toml_add_types(sample FAMILY friction SCHEMAS cone.schema.json)
