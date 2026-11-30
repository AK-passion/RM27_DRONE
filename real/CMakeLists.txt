cmake_minimum_required(VERSION 3.16)
project(rm_drone_real LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(RM_ENABLE_OPENVINO "Build the YOLO11 armor backend with OpenVINO" ON)
option(RM_ENABLE_VIO "Build the OpenVINS adapter" OFF)
option(RM_ENABLE_EGO "Build the optional EGO local planner (requires a depth sensor)" OFF)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs calib3d videoio aruco dnn)
find_package(Threads REQUIRED)

# ---------------------------------------------------------------------------
# Core non-ROS modules. Include root is real/ so headers use "control/...".
# ---------------------------------------------------------------------------
add_library(rm_control STATIC
  tasks/control/position_controller.cpp)
target_include_directories(rm_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rm_control PUBLIC Eigen3::Eigen yaml-cpp)

add_library(rm_planning STATIC
  tasks/planning/planning.cpp
  tasks/planning/mission.cpp)
target_include_directories(rm_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rm_planning PUBLIC rm_control Eigen3::Eigen yaml-cpp)

add_library(rm_estimation STATIC
  tasks/estimation/eskf.cpp)
target_include_directories(rm_estimation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rm_estimation PUBLIC rm_control Eigen3::Eigen yaml-cpp)

add_library(rm_marker STATIC tasks/landing/marker_pose.cpp)
target_include_directories(rm_marker PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_marker PUBLIC ${OpenCV_LIBS})

add_library(rm_vision STATIC
  tasks/vision/yolo_decoder.cpp
  tasks/vision/yolo_detector.cpp
  tasks/vision/armor_detector.cpp
  tasks/vision/camera_calibration.cpp
  tasks/vision/marker_landing.cpp)
target_include_directories(rm_vision PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_vision PUBLIC Eigen3::Eigen yaml-cpp rm_marker ${OpenCV_LIBS})
if(RM_ENABLE_OPENVINO)
  find_package(OpenVINO QUIET COMPONENTS Runtime)
  if(OpenVINO_FOUND)
    target_compile_definitions(rm_vision PRIVATE RM_HAVE_OPENVINO)
    target_link_libraries(rm_vision PRIVATE openvino::runtime)
    message(STATUS "OpenVINO found: YOLO11 armor backend enabled")
  else()
    message(WARNING "OpenVINO not found: only the traditional light-bar armor backend is available")
  endif()
endif()

if(RM_ENABLE_EGO)
  add_library(rm_ego STATIC
    tasks/ego/local_planner.cpp
    tasks/ego/vendor/bspline_opt/src/uniform_bspline.cpp
    tasks/ego/vendor/bspline_opt/src/bspline_optimizer.cpp
    tasks/ego/vendor/bspline_opt/src/gradient_descent_optimizer.cpp
    tasks/ego/vendor/path_searching/src/dyn_a_star.cpp
    tasks/ego/vendor/traj_utils/src/polynomial_traj.cpp
    tasks/ego/vendor/plan_manage/src/planner_manager.cpp)
  target_include_directories(rm_ego PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/tasks/ego
    ${CMAKE_CURRENT_SOURCE_DIR}/tasks/ego/vendor/bspline_opt/include
    ${CMAKE_CURRENT_SOURCE_DIR}/tasks/ego/vendor/path_searching/include
    ${CMAKE_CURRENT_SOURCE_DIR}/tasks/ego/vendor/traj_utils/include
    ${CMAKE_CURRENT_SOURCE_DIR}/tasks/ego/vendor/plan_env/include
    ${CMAKE_CURRENT_SOURCE_DIR}/tasks/ego/vendor/plan_manage/include)
  target_link_libraries(rm_ego PUBLIC rm_planning rm_control Eigen3::Eigen Threads::Threads)
endif()

# ---------------------------------------------------------------------------
# Hardware diagnostics kept from the existing real/ tooling.
# ---------------------------------------------------------------------------
add_executable(rm_drone_real
  src/main.cpp
  io/camera/camera.cpp)
target_include_directories(rm_drone_real PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_drone_real PRIVATE rm_vision Threads::Threads)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_sources(rm_drone_real PRIVATE io/serial/serial.cpp)
  target_compile_definitions(rm_drone_real PRIVATE RM_DRONE_LINUX_UART)
  add_executable(serial_test src/serial_test.cpp io/serial/serial.cpp)
  target_include_directories(serial_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(serial_test PRIVATE yaml-cpp Threads::Threads)
  install(TARGETS serial_test RUNTIME DESTINATION bin)
endif()

if(RM_ENABLE_VIO)
  find_path(OPENVINS_INCLUDE_DIR core/VioManager.h PATH_SUFFIXES open_vins)
  find_library(OPENVINS_LIBRARY ov_msckf_lib)
  if(NOT OPENVINS_INCLUDE_DIR OR NOT OPENVINS_LIBRARY)
    message(FATAL_ERROR "Install standalone OpenVINS and set CMAKE_PREFIX_PATH to its prefix")
  endif()
  add_library(rm_vio STATIC tasks/vio/vio.cpp)
  target_compile_features(rm_vio PUBLIC cxx_std_17)
  target_include_directories(rm_vio PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS} ${OPENVINS_INCLUDE_DIR})
  target_link_libraries(rm_vio PUBLIC Eigen3::Eigen ${OpenCV_LIBS} ${OPENVINS_LIBRARY})
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(vio_test src/vio_test.cpp io/camera/camera.cpp io/serial/serial.cpp)
    target_link_libraries(vio_test PRIVATE rm_vio yaml-cpp Threads::Threads)
    install(TARGETS vio_test RUNTIME DESTINATION bin)
  endif()
endif()

install(TARGETS rm_drone_real rm_control rm_planning rm_estimation rm_vision rm_marker
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
if(RM_ENABLE_EGO)
  install(TARGETS rm_ego ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
endif()
