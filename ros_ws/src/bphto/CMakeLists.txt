cmake_minimum_required(VERSION 3.9)
project(bphto LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(msgs_car REQUIRED)
find_package(OpenMP REQUIRED)
find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(bphto_optimizer STATIC src/trajectory_optimizer.cpp)
target_include_directories(bphto_optimizer PUBLIC include)
target_compile_features(bphto_optimizer PUBLIC cxx_std_17)
target_link_libraries(bphto_optimizer PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX)

add_executable(bphto_planner src/planner.cpp)
target_link_libraries(bphto_planner bphto_optimizer yaml-cpp)
ament_target_dependencies(bphto_planner rclcpp geometry_msgs msgs_car)

# Keep the floating-point optimizations used for the original experiments.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  foreach(target bphto_optimizer bphto_planner)
    target_compile_options(${target} PRIVATE -Ofast -Wall -Wextra -Wpedantic)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64|i.86)$")
      target_compile_options(${target} PRIVATE -mtune=corei7)
    endif()
  endforeach()
endif()

install(TARGETS bphto_planner DESTINATION lib/${PROJECT_NAME})

install(FILES config.yaml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
