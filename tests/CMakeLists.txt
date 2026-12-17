# Test programs. `ctest` runs all of them, and so does CI on every pull request.
# Tests always build in Debug-style mode for asserts: don't define NDEBUG here.

# Contract tests (owner: A). Every contracts_X.cpp is built in automatically.
pf_test(test_contracts
    SOURCES test_contracts.cpp
            contracts/contracts_A.cpp contracts/contracts_B.cpp contracts/contracts_C.cpp
            contracts/contracts_D.cpp contracts/contracts_E.cpp
    DEPS pf_core pf_problems pf_gen pf_editor pf_geo pf_io
)
# Each owner uncomments their own line in week 1, once their test file exists.
pf_test(test_core     SOURCES test_core.cpp     DEPS pf_core pf_gen pf_geo)      # A (pf_gen: maps for the 20-map test; W4 pf_geo: Bidirectional on the campus)
set_tests_properties(test_core PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
pf_test(test_problems SOURCES test_problems.cpp DEPS pf_problems pf_gen) # B (pf_gen: maps for the tour comparison)
pf_test(test_gen SOURCES test_gen.cpp contracts/contracts_D.cpp DEPS pf_gen pf_editor pf_geo)   # D (pf_geo: road blocking on the campus map)
set_tests_properties(test_gen PROPERTIES WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
pf_test(test_geo      SOURCES test_geo.cpp      DEPS pf_geo pf_io)               # E
set_tests_properties(test_geo PROPERTIES
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
# E's tests write small scratch files (road data, saved maps) here, inside the build folder
target_compile_definitions(test_geo PRIVATE PF_TEST_TMP="${CMAKE_CURRENT_BINARY_DIR}")
target_compile_definitions(test_contracts PRIVATE PF_TEST_TMP="${CMAKE_CURRENT_BINARY_DIR}")
# console_demo is a program to run by hand, not a test (A + D start it in week 1):
add_executable(console_demo console_demo.cpp)
target_link_libraries(console_demo PRIVATE pf_core pf_gen pf_problems)
pf_warnings(console_demo)
# The benchmark for the report (owner: D): run by hand from a Release build, see benchmark.cpp
add_executable(benchmark benchmark.cpp)
target_link_libraries(benchmark PRIVATE pf_core pf_gen pf_editor)
pf_warnings(benchmark)
