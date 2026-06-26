cmake_minimum_required(VERSION 3.8)
project(px2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(custom_msgs REQUIRED)
find_package(px3 REQUIRED)

find_package(OpenCV REQUIRED COMPONENTS
  core
  imgproc
  imgcodecs
  videoio
  highgui
  dnn
  video
  tracking
)

# The CI workflow installs the ONNX Runtime binary SDK under /usr/local.
# yolo_inference.h includes:
#   <onnxruntime/core/session/onnxruntime_cxx_api.h>
# Therefore the include root must contain the "onnxruntime/core/session" tree.
find_path(
  ONNX_RUNTIME_INCLUDE_DIR
  NAMES onnxruntime/core/session/onnxruntime_cxx_api.h
  HINTS
    /usr/local/include
    /usr/include
)

find_library(
  ONNX_RUNTIME_LIB
  NAMES onnxruntime
  HINTS
    /usr/local/lib
    /usr/local/lib64
    /usr/lib
    /usr/lib/x86_64-linux-gnu
)

if(NOT ONNX_RUNTIME_INCLUDE_DIR)
  message(FATAL_ERROR "ONNX Runtime header not found: onnxruntime/core/session/onnxruntime_cxx_api.h")
endif()

if(NOT ONNX_RUNTIME_LIB)
  message(FATAL_ERROR "ONNX Runtime library not found: libonnxruntime.so")
endif()

add_executable(${PROJECT_NAME}
  src/inference.cpp
  src/yolo_inference.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_include_directories(${PROJECT_NAME} PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ONNX_RUNTIME_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  ${ONNX_RUNTIME_LIB}
  ${OpenCV_LIBS}
  ament_index_cpp::ament_index_cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_msgs
  sensor_msgs
  cv_bridge
  image_transport
  ament_index_cpp
  custom_msgs
  px3
)

install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY data/
  DESTINATION share/${PROJECT_NAME}/data
)

install(
  DIRECTORY weights/
  DESTINATION share/${PROJECT_NAME}/weights
)

ament_package()
