# Third-party dependencies: Eigen, GTSAM, WPILib (wpiutil, wpinet, ntcore, datalog, wpimath,
# fields) and googletest. Everything that decides how they are built lives in this file, so
# a change here also changes the key of the shared prebuilt copy below.
#
# GTSAM_DEPS_CACHE=ON (default, except on Windows and in CI): the first configure builds the
# dependencies once and installs them into ${GTSAM_DEPS_CACHE_DIR}/<arch>-<key>. Every later
# configure, in any checkout or worktree, for x86 or arm64, finds them there. The key hashes
# this file, the compiler, the toolchain file and the build type. Remove the cache directory
# to start over.
# GTSAM_DEPS_CACHE=OFF: build them in-tree with FetchContent, as before.
#
# deps/CMakeLists.txt includes this file with GTSAM_DEPS_INSTALL set to build the prebuilt
# copy.

include(FetchContent)

# ---- How the dependencies are built (both modes) ----------------------------------------

set(CMAKE_CXX_STANDARD 23)
set(BUILD_SHARED_LIBS OFF)

set(EIGEN_BUILD_BLAS OFF)
set(EIGEN_BUILD_LAPACK OFF)
set(EIGEN_BUILD_CMAKE_PACKAGE ON)

set(GTSAM_COMPILE_OPTIONS_PRIVATE_DEBUG CACHE INTERNAL FORCE)
set(GTSAM_COMPILE_OPTIONS_PRIVATE_RELWITHDEBINFO CACHE INTERNAL FORCE)
set(GTSAM_ENABLE_BOOST_SERIALIZATION OFF)
set(GTSAM_USE_BOOST_FEATURES OFF)
set(GTSAM_BUILD_PYTHON OFF)
set(GTSAM_BUILD_EXAMPLES_ALWAYS OFF)
set(GTSAM_BUILD_TESTS OFF)
set(GTSAM_BUILD_UNSTABLE OFF) # nothing here uses gtsam_unstable
set(GTSAM_FORCE_SHARED_LIB OFF)
set(GTSAM_FORCE_STATIC_LIB ON)
set(GTSAM_USE_SYSTEM_EIGEN ON)

set(WPILIB_WITH_SIMULATION_MODULES OFF)
set(WPILIB_WITH_TESTS OFF)
set(WPILIB_WITH_WPILIB OFF) # hal, wpilibc, apriltag, ...: unused
set(WPILIB_NO_WERROR ON)
set(WPILIB_WITH_CSCORE OFF)
set(WPILIB_WITH_GUI OFF)
set(WPILIB_WITH_FIELDS ON) # AprilTag field layouts moved here in 2027
set(WPILIB_USE_SYSTEM_EIGEN ON) # the same Eigen as gtsam's

set(gtest_build_tests OFF CACHE BOOL "" INTERNAL)
set(gtest_build_samples OFF CACHE BOOL "" INTERNAL)
set(gtest_force_shared_crt ON CACHE BOOL "" INTERNAL) # for windows

macro(gtsam_declare_deps exclude)
    FetchContent_Declare(
        Eigen3
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG
            bc3b39870ecb690a623a3f49149a358b95c5781d # 5.0.1, same as WPILib v2027.0.0-alpha-8
        SYSTEM # Ignore warnings
        # Make gtsam (and our in-tree wpilib build) pick up this Eigen as our system Eigen
        OVERRIDE_FIND_PACKAGE
        ${exclude}
    )
    FetchContent_Declare(
        gtsam
        GIT_REPOSITORY https://github.com/borglab/gtsam
        # develop as of 2026-12-02: 4.3.0 plus post-release iSAM2/fixed-lag fixes
        GIT_TAG ea29c3220fa152f50957340b203e6d9744ecc7ab
        ${exclude}
    )
    FetchContent_Declare(
        allwpilib
        GIT_REPOSITORY https://github.com/wpilibsuite/allwpilib
        GIT_TAG refs/tags/v2027.0.0-alpha-8
        GIT_SHALLOW 1
        ${exclude}
    )
    FetchContent_Declare(
        googletest
        URL
            https://github.com/google/googletest/archive/03597a01ee50ed33e9dfd640b249b4be3799d395.zip
            ${exclude}
    )
endmacro()

# ---- Building the prebuilt copy (deps/CMakeLists.txt) -----------------------------------

if(GTSAM_DEPS_INSTALL)
    gtsam_declare_deps("")
    FetchContent_MakeAvailable(gtsam allwpilib googletest)
    return()
endif()

# ---- Using them -------------------------------------------------------------------------

set(_deps_cache_default ON)
if(WIN32 OR DEFINED ENV{CI})
    set(_deps_cache_default OFF)
endif()
option(
    GTSAM_DEPS_CACHE
    "Build the dependencies once into a shared prefix and reuse it"
    ${_deps_cache_default}
)
set(GTSAM_DEPS_CACHE_DIR
    "$ENV{HOME}/.cache/gtsam-deps"
    CACHE PATH
    "Where GTSAM_DEPS_CACHE keeps prebuilt dependencies"
)
set(WPILIB_DIR
    ""
    CACHE PATH
    "Path to an existing WPILib clone, if any (GTSAM_DEPS_CACHE=OFF)"
)

if(GTSAM_DEPS_CACHE)
    # The key: anything that changes the built libraries
    set(_toolchain "")
    if(CMAKE_TOOLCHAIN_FILE)
        file(READ "${CMAKE_TOOLCHAIN_FILE}" _toolchain)
    endif()
    file(READ "${CMAKE_CURRENT_LIST_FILE}" _self)
    string(
        SHA256 _key
        "${_self}|${_toolchain}|${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}|${CMAKE_CXX_COMPILER}|${CMAKE_C_COMPILER}|${CMAKE_BUILD_TYPE}|${CMAKE_SYSTEM_PROCESSOR}"
    )
    string(SUBSTRING "${_key}" 0 16 _key)
    set(_name "${CMAKE_SYSTEM_PROCESSOR}-${_key}")
    set(GTSAM_DEPS_PREFIX "${GTSAM_DEPS_CACHE_DIR}/${_name}")

    file(MAKE_DIRECTORY "${GTSAM_DEPS_CACHE_DIR}")
    # Other checkouts may be configuring at the same time; one builds, the rest wait
    file(LOCK "${GTSAM_DEPS_CACHE_DIR}/${_name}.lock" TIMEOUT 7200)
    if(NOT EXISTS "${GTSAM_DEPS_PREFIX}/.complete")
        set(_build "${GTSAM_DEPS_CACHE_DIR}/build-${_name}")
        message(
            STATUS
            "Building dependencies once into ${GTSAM_DEPS_PREFIX}; this takes a while"
        )
        set(_args
            -S
            "${CMAKE_CURRENT_LIST_DIR}/../deps"
            -B
            "${_build}"
            -G
            "${CMAKE_GENERATOR}"
            "-DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}"
            "-DCMAKE_INSTALL_PREFIX=${GTSAM_DEPS_PREFIX}"
            "-DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}"
            "-DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}"
        )
        if(CMAKE_TOOLCHAIN_FILE)
            list(APPEND _args "-DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}")
        endif()
        # Set CMAKE_BUILD_PARALLEL_LEVEL in the environment to limit the jobs
        foreach(
            _step
            IN
            ITEMS "${_args}" "--build;${_build}" "--install;${_build}"
        )
            execute_process(
                COMMAND ${CMAKE_COMMAND} ${_step}
                RESULT_VARIABLE _result
            )
            if(NOT _result EQUAL 0)
                message(
                    FATAL_ERROR
                    "Building the dependencies failed (in ${_build}); fix and reconfigure"
                )
            endif()
        endforeach()
        file(TOUCH "${GTSAM_DEPS_PREFIX}/.complete")
        file(REMOVE_RECURSE "${_build}")
    endif()
    file(LOCK "${GTSAM_DEPS_CACHE_DIR}/${_name}.lock" RELEASE)
    message(STATUS "Using prebuilt dependencies in ${GTSAM_DEPS_PREFIX}")

    list(PREPEND CMAKE_PREFIX_PATH "${GTSAM_DEPS_PREFIX}")
    # Cross toolchains only search their sysroot and CMAKE_FIND_ROOT_PATH
    list(APPEND CMAKE_FIND_ROOT_PATH "${GTSAM_DEPS_PREFIX}")
    find_package(Eigen3 REQUIRED NO_MODULE)
    find_package(GTSAM REQUIRED)
    foreach(
        _lib
        IN
        ITEMS wpiutil wpinet ntcore datalog wpimath fields
    )
        find_package(${_lib} REQUIRED)
    endforeach()
    find_package(GTest REQUIRED)
else()
    gtsam_declare_deps(EXCLUDE_FROM_ALL)
    message("Fetching Eigen and GTSAM")
    FetchContent_MakeAvailable(gtsam)
    if(WPILIB_DIR STREQUAL "")
        message("Fetching WPILib")
        FetchContent_MakeAvailable(allwpilib)
    else()
        # this probably doesnt work right if the build dir isnt clean
        add_subdirectory(
            ${WPILIB_DIR}
            ${CMAKE_BINARY_DIR}/allwpilib
            EXCLUDE_FROM_ALL
        )
    endif()
    FetchContent_MakeAvailable(googletest)
endif()
