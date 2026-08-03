cmake_minimum_required(VERSION 3.18)

project(3DWoodCount VERSION 0.7.0 LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_STANDARD 14)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(WPP_BUILD_YOLO_CONVERTER "Build the YOLOv5 TensorRT conversion utility" ON)
option(WPP_BUILD_CALC_DIAM "Build the standalone diameter calculator" ON)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

set(WPP_TENSORRT_ROOT "$ENV{TRT_DIR}" CACHE PATH "TensorRT installation root")
set(WPP_NATIVE_LIB_DIR "${PROJECT_SOURCE_DIR}/native/x86_64" CACHE PATH "Directory containing libgm.so and libgl.so")

if(EXISTS "${PROJECT_SOURCE_DIR}/third_party/opencv/lib/cmake/opencv4/OpenCVConfig.cmake")
  set(OpenCV_DIR "${PROJECT_SOURCE_DIR}/third_party/opencv/lib/cmake/opencv4" CACHE PATH "OpenCV CMake package directory")
endif()

find_package(CUDAToolkit REQUIRED)
find_package(OpenCV 4.10 REQUIRED COMPONENTS core imgproc imgcodecs calib3d aruco dnn photo features2d flann)
find_package(CURL REQUIRED)
find_package(Threads REQUIRED)
find_package(PahoMqttCpp CONFIG REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

find_path(JSONCPP_INCLUDE_DIR json/json.h PATH_SUFFIXES jsoncpp REQUIRED)
find_library(JSONCPP_LIBRARY NAMES jsoncpp REQUIRED)
find_path(ZLOG_INCLUDE_DIR zlog.h REQUIRED)
find_library(ZLOG_LIBRARY NAMES zlog REQUIRED)

set(_trt_hints
  "${WPP_TENSORRT_ROOT}"
  /usr
  /usr/local
  /usr/lib/x86_64-linux-gnu
)

find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  HINTS ${_trt_hints}
  PATH_SUFFIXES include
  REQUIRED
)
find_library(TENSORRT_LIBRARY nvinfer
  HINTS ${_trt_hints}
  PATH_SUFFIXES lib lib64 targets/x86_64-linux-gnu/lib
  REQUIRED
)
find_library(TENSORRT_PLUGIN_LIBRARY nvinfer_plugin
  HINTS ${_trt_hints}
  PATH_SUFFIXES lib lib64 targets/x86_64-linux-gnu/lib
  REQUIRED
)

find_library(WPP_GM_LIBRARY NAMES gm libgm.so
  PATHS "${WPP_NATIVE_LIB_DIR}"
  NO_DEFAULT_PATH
  REQUIRED
)
find_library(WPP_GL_LIBRARY NAMES gl libgl.so
  PATHS "${WPP_NATIVE_LIB_DIR}"
  NO_DEFAULT_PATH
  REQUIRED
)

add_library(TensorRT::nvinfer UNKNOWN IMPORTED)
set_target_properties(TensorRT::nvinfer PROPERTIES
  IMPORTED_LOCATION "${TENSORRT_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${TENSORRT_INCLUDE_DIR}"
)

add_library(TensorRT::nvinfer_plugin UNKNOWN IMPORTED)
set_target_properties(TensorRT::nvinfer_plugin PROPERTIES
  IMPORTED_LOCATION "${TENSORRT_PLUGIN_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${TENSORRT_INCLUDE_DIR}"
)

add_library(WPP::gm SHARED IMPORTED)
set_target_properties(WPP::gm PROPERTIES IMPORTED_LOCATION "${WPP_GM_LIBRARY}")
add_library(WPP::gl SHARED IMPORTED)
set_target_properties(WPP::gl PROPERTIES IMPORTED_LOCATION "${WPP_GL_LIBRARY}")

set(WPP_INCLUDE_DIRS
  "${PROJECT_SOURCE_DIR}/include"
  "${PROJECT_SOURCE_DIR}/ai"
  "${PROJECT_SOURCE_DIR}/pointlab"
  "${JSONCPP_INCLUDE_DIR}"
  "${ZLOG_INCLUDE_DIR}"
  "${TENSORRT_INCLUDE_DIR}"
)

function(wpp_target_defaults target)
  target_include_directories(${target} PRIVATE ${WPP_INCLUDE_DIRS})
  target_compile_definitions(${target} PRIVATE API_EXPORTS)
  target_compile_options(${target} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wno-deprecated-declarations;-Wno-sign-compare>
    $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>
  )
endfunction()

add_library(wpp_plugins SHARED ai/yololayer.cu)
wpp_target_defaults(wpp_plugins)
target_link_libraries(wpp_plugins PRIVATE TensorRT::nvinfer CUDA::cudart)

add_library(wpp_ai SHARED
  wpp_api.cpp
  ai/wpp_ai.cpp
  ai/calibrator.cpp
  ai/preprocess.cu
)
wpp_target_defaults(wpp_ai)
target_link_libraries(wpp_ai PRIVATE
  wpp_plugins
  TensorRT::nvinfer
  TensorRT::nvinfer_plugin
  CUDA::cudart
  Eigen3::Eigen
  ${OpenCV_LIBS}
  ${JSONCPP_LIBRARY}
  CURL::libcurl
  ${ZLOG_LIBRARY}
)

add_library(wpp_calib SHARED wpp_calib.cpp)
wpp_target_defaults(wpp_calib)
target_link_libraries(wpp_calib PRIVATE Eigen3::Eigen ${OpenCV_LIBS} ${ZLOG_LIBRARY})

add_executable(wpp wppmain.cpp)
wpp_target_defaults(wpp)
target_link_libraries(wpp PRIVATE
  wpp_ai
  wpp_calib
  WPP::gl
  WPP::gm
  PahoMqttCpp::paho-mqttpp3
  Threads::Threads
  ${JSONCPP_LIBRARY}
  ${ZLOG_LIBRARY}
)

if(WPP_BUILD_CALC_DIAM)
  add_executable(calcdiam calcdiam.cpp)
  wpp_target_defaults(calcdiam)
  target_link_libraries(calcdiam PRIVATE wpp_ai ${OpenCV_LIBS} ${JSONCPP_LIBRARY})
endif()

if(WPP_BUILD_YOLO_CONVERTER)
  add_executable(yolov5 yolov5.cpp ai/calibrator.cpp ai/preprocess.cu)
  wpp_target_defaults(yolov5)
  target_link_libraries(yolov5 PRIVATE
    wpp_plugins
    TensorRT::nvinfer
    CUDA::cudart
    ${OpenCV_LIBS}
  )
endif()

set_target_properties(wpp wpp_ai wpp_calib wpp_plugins PROPERTIES
  BUILD_RPATH "${CMAKE_BINARY_DIR}/lib;${WPP_NATIVE_LIB_DIR};${PROJECT_SOURCE_DIR}/third_party/opencv/lib"
)

message(STATUS "3DWoodCount ${PROJECT_VERSION}")
message(STATUS "CUDA toolkit: ${CUDAToolkit_VERSION}")
message(STATUS "TensorRT include: ${TENSORRT_INCLUDE_DIR}")
message(STATUS "TensorRT library: ${TENSORRT_LIBRARY}")
message(STATUS "OpenCV: ${OpenCV_VERSION} (${OpenCV_DIR})")
message(STATUS "Native libraries: ${WPP_NATIVE_LIB_DIR}")
