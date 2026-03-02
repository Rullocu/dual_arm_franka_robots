cmake_minimum_required(VERSION 3.0.2)
project(dual_arm)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Required to enable debugging. The "-g" flag exports required flags to debug the framework in the Gazebo plugin.
list(APPEND CMAKE_CXX_FLAGS "${GAZEBO_CXX_FLAGS}")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS} -g")

## Find catkin macros and libraries.
find_package(catkin REQUIRED COMPONENTS
    franka_gazebo
    geometry_msgs
    message_generation
    moveit_core
    moveit_planners_ompl
    moveit_ros_planning_interface
    roscpp
    sensor_msgs
)

## System dependencies are found with CMake's conventions.
find_package(Eigen3 REQUIRED)
find_package(Franka REQUIRED)
find_package(gazebo REQUIRED)

## Add the broccoli library as an external cmake project (https://gitlab.lrz.de/AM/broccoli):
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/broccoli_include.cmake)
find_package(broccoli REQUIRED COMPONENTS eigen zlib)

## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
add_service_files(FILES
    AddEnvironment.srv
    CoordMoveJS.srv
    CoordMoveTS.srv
    Grasp.srv
)

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
generate_messages(DEPENDENCIES
    geometry_msgs
    sensor_msgs
)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
    INCLUDE_DIRS
        include
    LIBRARIES
        dual_arm_library
    CATKIN_DEPENDS
        franka_gazebo
        geometry_msgs
        message_runtime
        moveit_core
        moveit_planners_ompl
        moveit_ros_planning_interface
        roscpp
        sensor_msgs
    DEPENDS
        broccoli
        Eigen3
        Franka
        gazebo
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${GAZEBO_INCLUDE_DIRS}
)

## Note on the projects libraries and executables:
## The project can either be used in simulation or in experiments on the real hardware.
## When used in SIMULATION, the two robots are simulated in Gazebo as a World Plugin (see GazeboRobot). Thus, this pack-
## age does not run a node. Instead the simulated robots are part of the "gazebo" node. The GazeboRobot also has a
## RosInterface that provide the dual arm services from within the Gazebo simulation.
## When used on the REAL HARDWARE, the project starts the real_robot_control_node. This node generates the connections
## to the two robots (RealRobot) and further the corresponding RosInterface for the dual arm control.
## The RosInterface has a reference to a RobotInterface, i.e. either a RealRobot or a GazeboRobot. The GazeboRobot
## implements the Gazebo WorldPlugin. As it implements the plugin, it must be built as a standalone library! Thus, the
## gazebo_robot_plugin_library library is built using the GazeboRobot.cpp as source file. NO OTHER FILE IS INCLUDED AS
## SOURCE FILE OF THE gazebo_robot_plugin_library. Instead, to access e.g. the planning context, the
## gazebo_robot_plugin_library library links against the dual_arm_library. Further, to access the RosInterface, it links
## against the ros_interface_library.
## To be consistent, we further build a real_robot_library based on RealRobot.cpp that links against the
## dual_arm_library to access planning context, motion framework etc.
## To sum up, the package builds:
##      - executables:
##          > real_robot_control_node that controls the real robots
##      - libraries:
##          > ros_interface_library that defines the ROS interface of the dual arm control logic
##          > gazebo_robot_plugin_library that implements the GazeboRobot as a simulation plugin for Gazebo
##          > real_robot_library that implements the interface and control of the real robots
##          > dual_arm_library that implements the core functionality of the package (planning etc.)

# dual_arm_library.
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/define_dual_arm_library_source_files.cmake)
add_library(dual_arm_library ${DUAL_ARM_LIBRARY_SOURCE_FILES})
add_dependencies(dual_arm_library ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})
target_link_libraries(dual_arm_library ${catkin_LIBRARIES} eat::broccoli Franka::Franka)

# real_robot_library.
add_library(real_robot_library SHARED ${CMAKE_CURRENT_SOURCE_DIR}/src/robot/RealRobot.cpp)
target_link_libraries(real_robot_library dual_arm_library)

# ros_interface_library.
add_library(ros_interface_library ${CMAKE_CURRENT_SOURCE_DIR}/src/ros_interface/RosInterface.cpp)
target_link_libraries(ros_interface_library real_robot_library)

# gazebo_robot_plugin_library.
link_directories(${GAZEBO_LIBRARY_DIRS})
add_library(gazebo_robot_plugin_library SHARED ${CMAKE_CURRENT_SOURCE_DIR}/src/robot/GazeboRobot.cpp)
target_link_libraries(gazebo_robot_plugin_library ${GAZEBO_LIBRARIES} dual_arm_library ros_interface_library)

# real_robot_control_node.
add_executable(real_robot_control_node src/robot/real_robot_control_node.cpp)
target_link_libraries(real_robot_control_node PRIVATE ros_interface_library real_robot_library PUBLIC ${catkin_LIBRARIES})
## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Build examples.
add_subdirectory(example)

#############
## Static Code Analysis - Make sure the following relative path is correct.
#############
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/ClangTools.cmake OPTIONAL RESULT_VARIABLE CLANG_TOOLS)
message(${CLANG_TOOLS})
if(CLANG_TOOLS)
    file(
            GLOB_RECURSE
            SOURCES
            ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
            # Further of your source directories.
    )
    file(
            GLOB_RECURSE
            HEADERS
            ${CMAKE_CURRENT_SOURCE_DIR}/include/*.h*
            # Further of your include directories.
    )
    add_format_target(${PROJECT_NAME} FILES ${SOURCES} ${HEADERS})
    add_tidy_target(${PROJECT_NAME} FILES ${SOURCES})
endif()

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_executables.html
# install(TARGETS ${PROJECT_NAME}_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
# install(TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_dual_arm.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
