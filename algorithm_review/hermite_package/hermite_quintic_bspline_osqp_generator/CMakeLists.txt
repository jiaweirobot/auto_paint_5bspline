cmake_minimum_required(VERSION 3.8)
project(hermite_quintic_bspline_osqp_generator)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(solver_vendor REQUIRED)

find_library(OSQP_LIBRARY NAMES osqp
  PATHS "${solver_vendor_DIR}/../../../lib"
  NO_DEFAULT_PATH REQUIRED)
find_library(QDLDL_LIBRARY NAMES qdldl
  PATHS "${solver_vendor_DIR}/../../../lib"
  NO_DEFAULT_PATH)

set(SOLVER_VENDOR_LINK_LIBS ${OSQP_LIBRARY})
if(QDLDL_LIBRARY)
  list(APPEND SOLVER_VENDOR_LINK_LIBS ${QDLDL_LIBRARY})
endif()

add_library(${PROJECT_NAME} SHARED
  src/quintic_bspline.cpp
  src/hermite_quintic_bspline_osqp_generator.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${solver_vendor_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    ${SOLVER_VENDOR_LINK_LIBS}
)

add_executable(${PROJECT_NAME}_demo
  src/hermite_quintic_bspline_osqp_generator_demo.cpp
)
target_compile_features(${PROJECT_NAME}_demo PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_demo ${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME}_demo rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(${PROJECT_NAME}_test test/test_generator.cpp)
  if(TARGET ${PROJECT_NAME}_test)
    target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})
  endif()
endif()

install(
  TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_demo
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch params DESTINATION share/${PROJECT_NAME})
install(
  PROGRAMS scripts/plot_hermite_quintic_bspline_osqp_generator.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  EXPORT export_${PROJECT_NAME}
  DESTINATION share/${PROJECT_NAME}/cmake
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 solver_vendor)
ament_package()
