cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME TrajectoryRobogamiController)
set(PROJECT_DESCRIPTION "Robogami arm on the torso tracking a stirring trajectory (circle or figure-eight)")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

# Check if the project is built inside mc_rtc
if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

find_package(mc_robogami REQUIRED)
find_package(mc_person REQUIRED) # person_* robot modules (the main robot)

add_subdirectory(src)

set(AROBASE "@")
configure_file(etc/TrajectoryRobogamiController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/TrajectoryRobogamiController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/TrajectoryRobogamiController.yaml" DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")
