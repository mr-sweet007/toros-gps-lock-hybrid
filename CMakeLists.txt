cmake_minimum_required(VERSION 3.16)
project(toros_gps_lock_hybrid LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(toros_hybrid_core
  src/target_selector.cpp
  src/hybrid_gps_lock_model.cpp
)
target_include_directories(toros_hybrid_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

enable_testing()
add_executable(test_hybrid_model test/test_hybrid_model.cpp)
target_link_libraries(test_hybrid_model PRIVATE toros_hybrid_core)
add_test(NAME test_hybrid_model COMMAND test_hybrid_model)
