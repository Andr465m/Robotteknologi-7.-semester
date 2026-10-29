cmake_minimum_required(VERSION 3.17)
cmake_policy(SET CMP0100 NEW)   # let AUTOMOC (Qt) process .hh headers
project(FollowOrbit)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)

find_package(gz-gui8 REQUIRED)
find_package(gz-rendering8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

qt5_add_resources(resources_RCC FollowOrbit.qrc)

add_library(FollowOrbit SHARED FollowOrbit.cc FollowOrbit.hh ${resources_RCC})
target_link_libraries(FollowOrbit
  gz-gui8::gz-gui8
  gz-rendering8::gz-rendering8
  gz-plugin2::register
)
