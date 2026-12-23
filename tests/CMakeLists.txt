add_executable(test_drop test_drop.cpp)
target_link_libraries(test_drop PRIVATE engine)
add_test(NAME drop COMMAND test_drop)
