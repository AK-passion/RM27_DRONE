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
add_library(rm_tracking STATIC tasks/tracking/tracker.cpp)
target_include_directories(rm_tracking PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_tracking PUBLIC Eigen3::Eigen yaml-cpp)

add_library(rm_planning STATIC tasks/planning/trajectory.cpp tasks/planning/planner.cpp)
target_include_directories(rm_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_planning PUBLIC Eigen3::Eigen yaml-cpp rm_tracking)

# 相机内参离线标定，不依赖串口或桌面环境。
add_executable(calibrate_camera calibration/calibrate_camera.cpp)
target_include_directories(calibrate_camera PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(calibrate_camera PRIVATE yaml-cpp ${OpenCV_LIBS})

# 两条视觉链路共用标定读取，彼此独立。
add_library(rm_calibration STATIC io/camera/calibration.cpp)
target_include_directories(rm_calibration PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_calibration PUBLIC ${OpenCV_LIBS} Eigen3::Eigen yaml-cpp)

add_library(rm_aruco STATIC tasks/aruco/marker.cpp)
target_link_libraries(rm_aruco PUBLIC rm_calibration)

add_library(rm_armor STATIC
  tasks/armor/yolo.cpp
  tasks/armor/detector.cpp
  tasks/armor/solver.cpp)
target_link_libraries(rm_armor PUBLIC rm_calibration)
if(RM_ENABLE_OPENVINO)
  find_package(OpenVINO QUIET COMPONENTS Runtime)
  if(OpenVINO_FOUND)
    target_compile_definitions(rm_armor PRIVATE RM_HAVE_OPENVINO)
    target_link_libraries(rm_armor PRIVATE openvino::runtime)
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
target_link_libraries(rm_strike PUBLIC rm_armor yaml-cpp)

add_library(rm_visual_debug STATIC tools/visual_debug.cpp)
target_link_libraries(rm_visual_debug PUBLIC rm_telemetry rm_planning Threads::Threads)

# 每种驱动只编译一次。独立视觉程序不链接串口。
add_library(rm_camera STATIC io/camera/camera.cpp)
target_include_directories(rm_camera PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_camera PUBLIC yaml-cpp Threads::Threads ${OpenCV_LIBS})

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_library(rm_serial STATIC io/serial/serial.cpp)
  target_include_directories(rm_serial PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(rm_serial PUBLIC Eigen3::Eigen yaml-cpp Threads::Threads)
endif()

add_executable(traj_test src/traj_test.cpp)
target_link_libraries(traj_test PRIVATE rm_aruco)
add_executable(armor_test src/armor_test.cpp)
target_link_libraries(armor_test PRIVATE rm_armor)
foreach(app traj_test armor_test)
  target_link_libraries(${app} PRIVATE rm_camera rm_planning rm_visual_debug)
  if(TARGET rm_serial)
    target_link_libraries(${app} PRIVATE rm_serial)
    target_compile_definitions(${app} PRIVATE RM_DRONE_LINUX_UART)
  endif()
endforeach()
install(TARGETS traj_test armor_test RUNTIME DESTINATION bin)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(capture calibration/capture.cpp)
  target_link_libraries(capture PRIVATE rm_camera rm_telemetry)

  add_executable(camera_test src/camera_test.cpp)
  target_link_libraries(camera_test PRIVATE rm_camera rm_telemetry)

  add_executable(aruco_test src/aruco_test.cpp)
  target_link_libraries(aruco_test PRIVATE rm_camera rm_aruco rm_visual_debug)

  add_executable(serial_test src/serial_test.cpp)
  target_link_libraries(serial_test PRIVATE rm_serial rm_telemetry)

  install(TARGETS capture camera_test aruco_test serial_test RUNTIME DESTINATION bin)
endif()

install(TARGETS calibrate_camera rm_planning rm_tracking rm_calibration rm_armor rm_aruco rm_strike
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
