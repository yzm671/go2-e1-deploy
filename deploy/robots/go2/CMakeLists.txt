# Modified for the Go2 E1 deployment experiment. See NOTICE.md.
cmake_minimum_required(VERSION 3.12)
project(go2_controller)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(ORT_DIR "${PROJECT_SOURCE_DIR}/../../thirdparty/onnxruntime-linux-x64-1.22.0")
set(SDK "" CACHE PATH "Optional local unitree_sdk2 checkout")
if(SDK)
  include_directories(${SDK}/include ${SDK}/thirdparty/include ${SDK}/thirdparty/include/ddscxx)
  link_directories(${SDK}/lib/x86_64 ${SDK}/thirdparty/lib/x86_64)
endif()
include("${PROJECT_SOURCE_DIR}/OnnxRuntime.cmake")

find_package(Boost REQUIRED COMPONENTS program_options)
find_package(yaml-cpp REQUIRED)

include_directories(
  /usr/include/eigen3
  /usr/local/include/ddscxx # dds
  /usr/local/include/iceoryx/v2.0.2 # dds
  include
  ${ORT_DIR}/include
  ${PROJECT_SOURCE_DIR}/../../include/
)

link_libraries(
  unitree_sdk2 ddsc ddscxx rt pthread # dds
  libboost_program_options.a libyaml-cpp.a fmt
  ${GO2_ORT_LINK}
)

file(GLOB_RECURSE ADD_SRC_LIST
  src/*.cpp
)

add_library(${PROJECT_NAME}_lib ${ADD_SRC_LIST})
link_libraries(${PROJECT_NAME}_lib)

add_executable(go2_ctrl main.cpp)
