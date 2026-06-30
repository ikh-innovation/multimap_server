cmake_minimum_required(VERSION 2.8.3)
project(multimap_server)

find_package(catkin REQUIRED
        COMPONENTS
            roscpp
            nav_msgs
            tf2
            roslib
            multimap_server_msgs
        )

find_package(Bullet REQUIRED)
find_package(SDL2 REQUIRED)

# Try to locate SDL2_image first. Only fall back to installing it (and dropping
# in the bundled cmake config) when it is genuinely missing. Note: use EXISTS to
# test for the file -- if(NOT "<string>") tests string truthiness, not the path.
set(SDL2_IMAGE_CMAKE_DIR "/usr/lib/x86_64-linux-gnu/cmake/sdl2_image")
find_package(SDL2_image QUIET)
if(NOT SDL2_image_FOUND)
    message(STATUS "SDL2_image not found; attempting to install it")
    execute_process(
        COMMAND sudo apt-get install -y libsdl2-image-dev
        RESULT_VARIABLE SDL2_IMAGE_APT_RESULT)
    if(NOT SDL2_IMAGE_APT_RESULT EQUAL 0)
        message(FATAL_ERROR
            "Failed to install libsdl2-image-dev (apt-get returned ${SDL2_IMAGE_APT_RESULT}).\n"
            "Install it manually or via: rosdep install --from-paths src --ignore-src")
    endif()

    # Drop the bundled cmake config only if it is still not discoverable.
    if(NOT EXISTS "${SDL2_IMAGE_CMAKE_DIR}/sdl2_image-config.cmake")
        if(NOT EXISTS "${SDL2_IMAGE_CMAKE_DIR}")
            execute_process(COMMAND sudo mkdir -p "${SDL2_IMAGE_CMAKE_DIR}")
        endif()
        message(STATUS "Installing bundled sdl2_image cmake config into ${SDL2_IMAGE_CMAKE_DIR}")
        execute_process(
            COMMAND sudo cp "${CMAKE_CURRENT_LIST_DIR}/cmake/sdl2_image-config.cmake" "${SDL2_IMAGE_CMAKE_DIR}/")
    endif()

    # Re-run discovery; now it must succeed.
    find_package(SDL2_image REQUIRED)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP yaml-cpp REQUIRED)
if(YAMLCPP_VERSION VERSION_GREATER "0.5.0")
    add_definitions(-DHAVE_YAMLCPP_GT_0_5_0)
endif()

catkin_package(
    INCLUDE_DIRS
        include
    LIBRARIES
        multimap_server_image_loader
    CATKIN_DEPENDS
        roscpp
        nav_msgs
        tf2
        multimap_server_msgs
)

include_directories(
    include
    ${BULLET_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
    ${SDL2_INCLUDE_DIR}
    ${SDL2_IMAGE_INCLUDE_DIRS}
    ${YAMLCPP_INCLUDE_DIRS}
)

add_library(multimap_server_image_loader src/image_loader.cpp)
add_dependencies(multimap_server_image_loader ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(multimap_server_image_loader
    ${BULLET_LIBRARIES}
    ${catkin_LIBRARIES}
    ${SDL2_LIBRARY}
    ${SDL2_IMAGE_LIBRARIES}
)

add_executable(multimap_server src/main.cpp)
add_dependencies(multimap_server ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} multimap_server_msgs_generate_messages_cpp )
target_link_libraries(multimap_server
    multimap_server_image_loader
    ${YAMLCPP_LIBRARIES}
    ${catkin_LIBRARIES}
)

add_executable(online_map_saver src/online_map_saver.cpp)
add_dependencies(online_map_saver ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} multimap_server_msgs_generate_messages_cpp)
target_link_libraries(online_map_saver
    ${YAMLCPP_LIBRARIES}
    ${catkin_LIBRARIES}
)


## Install executables and/or libraries
install(TARGETS multimap_server multimap_server_image_loader online_map_saver
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

## Install project namespaced headers
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE)
