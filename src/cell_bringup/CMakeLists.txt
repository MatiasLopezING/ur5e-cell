cmake_minimum_required(VERSION 3.16)
project(cell_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Checks that every launch file in this package at least imports and builds
  # its LaunchDescription. Cheap, and it catches most typos before you wait
  # for Gazebo to start.
  ament_add_pytest_test(launch_files_are_valid test/test_launch_files.py)

  # The world decides which physics engine runs, and both ways it can be wrong
  # fail quietly: a world that declares one plugin of its own stops getting the
  # default set, and an engine named wrongly falls back instead of being refused.
  ament_add_pytest_test(world_names_the_engine test/test_worlds.py)
endif()

ament_package()
