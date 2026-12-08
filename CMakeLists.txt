cmake_minimum_required(VERSION 3.28..3.32)

project(gtsam-playground C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(MSVC)
    add_compile_definitions(_ENABLE_EXTENDED_ALIGNED_STORAGE)
endif()
add_compile_options("$<$<C_COMPILER_ID:MSVC>:/utf-8>")
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")

set(CMAKE_CXX_STANDARD 23)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_INSTALL_RPATH "lib")

# redirect output binaries
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# use ccache if we got it
# find_program(CCACHE_PRESENT "ccache")
# if(CCACHE_PRESENT)
#   message("Using Ccache")
#   set(CMAKE_C_COMPILER_LAUNCHER "ccache")
#   set(CMAKE_CXX_COMPILER_LAUNCHER "ccache")
# endif()

find_package(OpenCV REQUIRED COMPONENTS core calib3d)

# Eigen, GTSAM, WPILib and googletest: prebuilt once and shared, or fetched; see the file
include(cmake/deps.cmake)

add_library(
    gtsam-localizer
    src/localizer.cpp
    src/TagModel.cpp
    src/gtsam_utils.cpp
    src/config.cpp
    src/camera_listener.cpp
    src/odom_listener.cpp
    src/data_publisher.cpp
    src/config_listener.cpp
)

target_include_directories(gtsam-localizer PUBLIC ${OpenCV_INCLUDE_DIRS})

target_link_libraries(
    gtsam-localizer
    PUBLIC wpimath fields ntcore gtsam ${OpenCV_LIBS}
)

if(MSVC)
    target_link_libraries(gtsam-localizer PUBLIC dbghelp.lib)
endif()

add_executable(gtsam-node src/gtsam_tags_node.cpp)

target_link_libraries(gtsam-node gtsam-localizer)

install(TARGETS gtsam-node)

# Replays a sim wpilog's node inputs over NT in real time; see sim/README.md
add_executable(nt-replay tools/nt_replay.cpp)
target_link_libraries(nt-replay ntcore datalog)

# Records the node's NT inputs and outputs on the coprocessor; see tools/README.md
add_executable(gtsam-recorder tools/gtsam_recorder.cpp)
target_link_libraries(gtsam-recorder ntcore datalog)
target_include_directories(gtsam-recorder PRIVATE ${PROJECT_SOURCE_DIR}/src)

enable_testing()

add_executable(
    localizer_test
    test/Test_Localizer.cpp
    test/Test_Config.cpp
    test/Test_OdomNoise.cpp
    test/Test_LocalizerRunner.cpp
    test/Test_InputValidation.cpp
)

target_link_libraries(localizer_test GTest::gtest_main gtsam-localizer)
target_include_directories(localizer_test PRIVATE ${PROJECT_SOURCE_DIR}/src)

include(GoogleTest)
if(NOT CMAKE_CROSSCOMPILING)
    gtest_discover_tests(localizer_test WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})
endif()
