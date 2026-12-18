cmake_minimum_required(VERSION 3.31)
project(dice_sim LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)
include(CTest)
option(DICE_BUILD_APP "Build the interactive GLFW/OpenGL simulator" ON)

set(GLFW_BUILD_DOCS OFF)
set(GLFW_BUILD_EXAMPLES OFF)
set(GLFW_BUILD_TESTS OFF)
set(GLFW_INSTALL OFF)
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
set(GLM_BUILD_LIBRARY OFF)
set(GLM_BUILD_TESTS OFF)
set(GLM_BUILD_INSTALL OFF)

foreach(dependency IN ITEMS glfw glm)
    string(TOUPPER "${dependency}" dependency_upper)
    if(NOT FETCHCONTENT_SOURCE_DIR_${dependency_upper} AND
       EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.deps/${dependency}/CMakeLists.txt")
        set(FETCHCONTENT_SOURCE_DIR_${dependency_upper} "${CMAKE_CURRENT_SOURCE_DIR}/.deps/${dependency}")
    endif()
endforeach()

FetchContent_Declare(glfw
    URL https://codeload.github.com/glfw/glfw/tar.gz/refs/tags/3.4
)
FetchContent_Declare(glm
    URL https://codeload.github.com/g-truc/glm/tar.gz/refs/tags/1.0.1
)
FetchContent_MakeAvailable(glm)

# A CLion MinGW build can otherwise pick up a different toolchain's DLLs
# from PATH when launched from Explorer or an elevated shell.
if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_link_options(-static)
endif()

add_library(dice_physics STATIC src/physics.cpp src/collision.cpp)
target_include_directories(dice_physics PUBLIC include)
target_link_libraries(dice_physics PUBLIC glm::glm)

find_package(Threads REQUIRED)
add_library(dice_trials STATIC src/trial.cpp src/statistics.cpp src/csv.cpp)
target_link_libraries(dice_trials PUBLIC dice_physics Threads::Threads)

add_executable(dice_batch src/batch.cpp)
target_link_libraries(dice_batch PRIVATE dice_trials)

if(DICE_BUILD_APP)
    FetchContent_MakeAvailable(glfw)
    set(OpenGL_GL_PREFERENCE LEGACY)
    find_package(OpenGL REQUIRED)
    add_executable(dice_sim main.cpp src/renderer.cpp)
    target_link_libraries(dice_sim PRIVATE dice_trials glfw OpenGL::GL)
    if(WIN32)
        target_sources(dice_sim PRIVATE src/save_dialog.cpp)
        target_link_libraries(dice_sim PRIVATE comdlg32)
    endif()
endif()

if(BUILD_TESTING)
    foreach(suite IN ITEMS physics interaction rounded replay)
        add_executable(${suite}_tests tests/${suite}_tests.cpp)
        target_link_libraries(${suite}_tests PRIVATE dice_physics)
        add_test(NAME ${suite}_tests COMMAND ${suite}_tests)
    endforeach()
    target_link_libraries(replay_tests PRIVATE dice_trials)
    add_test(NAME batch_reproducibility
        COMMAND ${CMAKE_COMMAND} -DBATCH=$<TARGET_FILE:dice_batch>
                -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/batch.cmake)
endif()
