# Lightweight tests: plain executables + assert, wired into CTest.
# No external test framework, to keep the tree dependency-free.
add_executable(test_geometry test_geometry.cpp)
target_link_libraries(test_geometry PRIVATE schwire::schwire)
add_test(NAME geometry COMMAND test_geometry)

add_executable(test_grid test_grid.cpp)
target_link_libraries(test_grid PRIVATE schwire::schwire)
add_test(NAME grid COMMAND test_grid)

add_executable(test_pathfinder test_pathfinder.cpp)
target_link_libraries(test_pathfinder PRIVATE schwire::schwire)
add_test(NAME pathfinder COMMAND test_pathfinder)

add_executable(test_router test_router.cpp)
target_link_libraries(test_router PRIVATE schwire::schwire)
add_test(NAME router COMMAND test_router)
