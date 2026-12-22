cmake_minimum_required(VERSION 3.16)
project(drone LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(RM_ENABLE_OPENVINO "Build the YOLO11 armor backend with OpenVINO" ON)
option(RM_ENABLE_FOXGLOVE "Build Foxglove live diagnostics" OFF)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
set(OPENCV_COMPONENTS core imgproc imgcodecs calib3d videoio aruco dnn)
find_package(OpenCV 4 REQUIRED COMPONENTS ${OPENCV_COMPONENTS})
find_package(Threads REQUIRED)

# 调试后端独立构建，不让 Foxglove 依赖进入业务模块。
add_library(rm_telemetry STATIC tools/telemetry.cpp)
target_include_directories(rm_telemetry PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_telemetry PUBLIC ${OpenCV_LIBS})
if(RM_ENABLE_FOXGLOVE)
  find_package(foxglove-sdk CONFIG REQUIRED)
  foxglove_sdk_add_cpp_library(foxglove_cpp TYPE STATIC REMOTE_ACCESS OFF)
  target_compile_definitions(rm_telemetry PRIVATE RM_HAVE_FOXGLOVE)
  target_link_libraries(rm_telemetry PRIVATE foxglove_cpp Threads::Threads)
endif()

# ---------------------------------------------------------------------------
# Core non-ROS modules. Include root is real/ so headers use "tasks/...".
# ---------------------------------------------------------------------------
add_library(rm_planning STATIC tasks/planning/trajectory.cpp)
target_include_directories(rm_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rm_planning PUBLIC Eigen3::Eigen yaml-cpp)

# 相机内参离线标定，不依赖串口或桌面环境。
add_executable(calibrate_camera calibration/calibrate_camera.cpp)
target_include_directories(calibrate_camera PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(calibrate_camera PRIVATE yaml-cpp ${OpenCV_LIBS})

add_library(rm_marker STATIC tasks/localization/marker.cpp)
target_include_directories(rm_marker PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_marker PUBLIC ${OpenCV_LIBS} Eigen3::Eigen yaml-cpp)

add_library(rm_vision STATIC
  tasks/vision/yolo.cpp
  tasks/vision/detector.cpp
  tasks/vision/solver.cpp
  tools/camera_calibration.cpp)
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

# Offline target tracking and guidance. No serial I/O.
add_library(rm_strike STATIC
  tasks/strike/target_tracker.cpp
  tasks/strike/strike.cpp)
target_include_directories(rm_strike PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(rm_strike PUBLIC rm_vision yaml-cpp)

# ---------------------------------------------------------------------------
# Hardware diagnostics kept from the existing real/ tooling.
# ---------------------------------------------------------------------------
add_executable(drone
  src/main.cpp
  src/diagnostics.cpp
  io/camera/camera.cpp)
target_include_directories(drone PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(drone PRIVATE rm_vision rm_strike rm_telemetry Threads::Threads)

add_library(rm_visual_debug STATIC tools/visual_debug.cpp)
target_link_libraries(rm_visual_debug PUBLIC rm_telemetry Eigen3::Eigen yaml-cpp Threads::Threads)

add_executable(traj_test src/traj_test.cpp io/camera/camera.cpp tools/camera_calibration.cpp)
target_link_libraries(traj_test PRIVATE rm_marker rm_planning rm_visual_debug)
install(TARGETS traj_test RUNTIME DESTINATION bin)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_sources(traj_test PRIVATE io/serial/serial.cpp)
  target_compile_definitions(traj_test PRIVATE RM_DRONE_LINUX_UART)
  add_executable(capture calibration/capture.cpp io/camera/camera.cpp)
  target_include_directories(capture PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(capture PRIVATE rm_telemetry yaml-cpp Threads::Threads ${OpenCV_LIBS})
  install(TARGETS capture RUNTIME DESTINATION bin)

  target_sources(drone PRIVATE io/serial/serial.cpp)
  target_compile_definitions(drone PRIVATE RM_DRONE_LINUX_UART)
  add_executable(camera_test src/camera_test.cpp io/camera/camera.cpp)
  target_include_directories(camera_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(camera_test PRIVATE rm_telemetry yaml-cpp Threads::Threads ${OpenCV_LIBS})
  install(TARGETS camera_test RUNTIME DESTINATION bin)

  # 独立视觉观测，不链接 Serial。
  foreach(visual_test armor_test aruco_test)
    add_executable(${visual_test} src/${visual_test}.cpp io/camera/camera.cpp)
    target_link_libraries(${visual_test} PRIVATE rm_vision rm_visual_debug)
    install(TARGETS ${visual_test} RUNTIME DESTINATION bin)
  endforeach()

  add_executable(serial_test src/serial_test.cpp io/serial/serial.cpp)
  target_include_directories(serial_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(serial_test PRIVATE rm_telemetry yaml-cpp Threads::Threads ${OpenCV_LIBS})
  install(TARGETS serial_test RUNTIME DESTINATION bin)
endif()

install(TARGETS drone calibrate_camera rm_planning rm_vision rm_marker rm_strike
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
