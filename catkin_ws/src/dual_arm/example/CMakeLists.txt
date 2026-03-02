add_executable(coordinated_motion coordinated_motion.cpp)
target_include_directories(coordinated_motion PRIVATE include ${catkin_INCLUDE_DIRS})
target_link_libraries(coordinated_motion PRIVATE dual_arm_library ${catkin_LIBRARIES})

add_executable(milestone_demo milestone_demo.cpp)
target_include_directories(milestone_demo PRIVATE include ${catkin_INCLUDE_DIRS})
target_link_libraries(milestone_demo PRIVATE dual_arm_library ${catkin_LIBRARIES})

add_executable(generate_ply generate_ply.cpp)
target_include_directories(generate_ply PRIVATE include ${catkin_INCLUDE_DIRS})
target_link_libraries(generate_ply PRIVATE dual_arm_library ${catkin_LIBRARIES})

add_executable(milestone_demo_grasp_drop milestone_demo_grasp_drop.cpp)
target_include_directories(milestone_demo_grasp_drop PRIVATE include ${catkin_INCLUDE_DIRS})
target_link_libraries(milestone_demo_grasp_drop PRIVATE dual_arm_library ${catkin_LIBRARIES})
