cmake_minimum_required(VERSION 3.16)
project(DroneSwarm VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Disable unused SFML modules to speed up FetchContent build
set(SFML_BUILD_AUDIO     OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_NETWORK   OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_EXAMPLES  OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_DOC       OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_TEST_SUITE OFF CACHE BOOL "" FORCE)

include(FetchContent)
FetchContent_Declare(
    SFML
    GIT_REPOSITORY https://github.com/SFML/SFML.git
    GIT_TAG        2.6.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(SFML)

set(SOURCES
    src/main.cpp
    src/Grid.cpp
    src/AStar.cpp
    src/Logger.cpp
    src/Drone.cpp
    src/SwarmCoordinator.cpp
    src/Simulation.cpp
)

add_executable(DroneSwarm ${SOURCES})
target_include_directories(DroneSwarm PRIVATE include)
target_link_libraries(DroneSwarm PRIVATE sfml-graphics sfml-window sfml-system)

# Copy SFML DLLs next to the .exe on Windows (dynamic build)
if(WIN32 AND BUILD_SHARED_LIBS)
    add_custom_command(TARGET DroneSwarm POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:sfml-graphics>
            $<TARGET_FILE:sfml-window>
            $<TARGET_FILE:sfml-system>
            $<TARGET_FILE_DIR:DroneSwarm>
    )
endif()

if(UNIX)
    target_link_libraries(DroneSwarm PRIVATE pthread)
endif()