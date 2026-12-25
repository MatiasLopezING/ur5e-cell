cmake_minimum_required(VERSION 3.8)
project(cell_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Guards on the descriptions themselves. See the test file for why each one
  # exists; both failures they catch are silent at build time and loud, late
  # and misleading at launch time.
  ament_add_pytest_test(test_descriptions test/test_descriptions.py)
endif()

ament_package()
