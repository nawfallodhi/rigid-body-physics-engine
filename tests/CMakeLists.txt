add_executable(test_drop test_drop.cpp)
target_link_libraries(test_drop PRIVATE engine)
add_test(NAME drop COMMAND test_drop)

add_executable(test_collisions test_collisions.cpp)
target_link_libraries(test_collisions PRIVATE engine)
add_test(NAME collisions COMMAND test_collisions)

add_executable(test_broadphase test_broadphase.cpp)
target_link_libraries(test_broadphase PRIVATE engine)
add_test(NAME broadphase COMMAND test_broadphase)