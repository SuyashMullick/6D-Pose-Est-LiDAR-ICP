cmake_minimum_required(VERSION 3.10)
project(icp_cpp)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use Clang but default to libstdc++ (GCC ABI) to match Open3D symbols
set(CMAKE_CXX_COMPILER "clang++")
# Do NOT set -stdlib=libc++ here

# Link against libc++ because libOpen3D.so depends on it
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -lc++ -lc++abi")

# Point to our local Open3D installation
set(Open3D_DIR "${CMAKE_SOURCE_DIR}/../open3d_install/lib/cmake/Open3D")

find_package(Open3D REQUIRED)

add_executable(icp_cpp icp.cpp)
target_link_libraries(icp_cpp Open3D::Open3D)

# Copy the exported point clouds to the build directory for easy access
file(COPY ${CMAKE_SOURCE_DIR}/../data/exported/scene.ply DESTINATION ${CMAKE_BINARY_DIR})
file(COPY ${CMAKE_SOURCE_DIR}/../data/exported/model.ply DESTINATION ${CMAKE_BINARY_DIR})
