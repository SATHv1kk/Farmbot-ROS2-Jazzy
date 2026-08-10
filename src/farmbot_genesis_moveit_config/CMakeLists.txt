cmake_minimum_required(VERSION 3.8)
project(farmbot_genesis_moveit_config)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS
    scripts/benchmark_planners.py
    scripts/coverage_path.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
