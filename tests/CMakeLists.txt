### Unit tests
#
#   Only configured when CATKIN_ENABLE_TESTING is true.

# These dependencies are only needed for unit testing
find_package(roslaunch REQUIRED)
find_package(rostest REQUIRED)

# Check all the launch/*.launch files
roslaunch_add_file_check(../launch)

# C++ gtests
catkin_add_gtest(test_packet test_packet.cpp)
target_link_libraries(test_packet ${catkin_LIBRARIES})
catkin_add_gtest(test_ncom_utils test_ncom_utils.cpp)
target_link_libraries(test_ncom_utils ${PROJECT_NAME}_ncom_utils ${catkin_LIBRARIES})

# Fault injection: calls to poll()/recvfrom() (and their _FORTIFY_SOURCE variants)
# from the ncom_utils library are redirected to wrappers in the test (--wrap needs
# GNU ld, gold or lld)
catkin_add_gtest(test_socket_faults test_socket_faults.cpp)
target_link_libraries(test_socket_faults ${PROJECT_NAME}_ncom_utils ${catkin_LIBRARIES}
                      "-Wl,--wrap=poll,--wrap=recvfrom,--wrap=__poll_chk,--wrap=__recvfrom_chk")

# ROS rostests
add_rostest_gtest(test_system system.test system.cpp)
add_dependencies(test_system ${catkin_EXPORTED_TARGETS})
target_link_libraries(test_system ${catkin_LIBRARIES})

