# This file is used to include the external cmake project broccoli into the package:
if (NOT broccoli_DIR)
    # Configure and install broccoli (if not already done by super-project)
    configure_file(${CMAKE_SOURCE_DIR}/cmake/broccoli.CMakeLists.txt.in ${CMAKE_BINARY_DIR}/broccoli/download/CMakeLists.txt)
    execute_process(COMMAND ${CMAKE_COMMAND} -G "${CMAKE_GENERATOR}" .
        RESULT_VARIABLE result
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/broccoli/download)
    if(result)
       message(FATAL_ERROR "CMake step for broccoli failed: ${result}")
    endif()
    execute_process(COMMAND ${CMAKE_COMMAND} --build .
        RESULT_VARIABLE result
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/broccoli/download)
    if(result)
        message(FATAL_ERROR "Build step for broccoli failed: ${result}")
    endif()

    add_custom_target(update-broccoli
        COMMAND ${CMAKE_COMMAND} --build . --target broccoli-update
        COMMAND ${CMAKE_COMMAND} --build . --target all
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/broccoli/download)

    set(broccoli_DIR ${CMAKE_BINARY_DIR}/broccoli)
endif()
