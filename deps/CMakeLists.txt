# Builds and installs the prebuilt dependencies for GTSAM_DEPS_CACHE; cmake/deps.cmake runs
# this itself, so there is no need to build it by hand.
cmake_minimum_required(VERSION 3.28..3.32)

project(gtsam-playground-deps C CXX)

set(GTSAM_DEPS_INSTALL ON)
include(${CMAKE_CURRENT_LIST_DIR}/../cmake/deps.cmake)
