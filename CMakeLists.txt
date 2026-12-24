cmake_minimum_required(VERSION 3.16)
project(rk3576_edge_vision LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(ENABLE_RKNN   "Enable RK3576 dual-core RKNN runtime" OFF)
option(ENABLE_MPP    "Enable RK3576 MPP hardware encoder" OFF)
option(ENABLE_RGA    "Enable RK3576 RGA hardware preprocessing" OFF)
option(ENABLE_FFMPEG "Enable libavformat fMP4/TS muxer" OFF)
option(ENABLE_ZLM    "Enable ZLMediaKit RTSP C SDK (libmk_api)" OFF)
option(ENABLE_ALSA   "Enable ALSA USB audio capture" ON)

find_path(EIGEN3_INCLUDE_DIR Eigen/Core
    HINTS
        /usr/include/eigen3
        /usr/local/include/eigen3
        $ENV{HOME}/local/usr/include/eigen3
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen3
)
if(NOT EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen3 headers not found. Install libeigen3-dev or set EIGEN3_INCLUDE_DIR.")
endif()
message(STATUS "Eigen3 headers found: ${EIGEN3_INCLUDE_DIR}")

add_library(bytetrack STATIC
    third_party/ByteTrack-cpp/src/BYTETracker.cpp
    third_party/ByteTrack-cpp/src/KalmanFilter.cpp
    third_party/ByteTrack-cpp/src/Object.cpp
    third_party/ByteTrack-cpp/src/Rect.cpp
    third_party/ByteTrack-cpp/src/STrack.cpp
    third_party/ByteTrack-cpp/src/lapjv.cpp
)
target_include_directories(bytetrack SYSTEM PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ByteTrack-cpp/include
    ${EIGEN3_INCLUDE_DIR}
)
target_compile_options(bytetrack PRIVATE -O2)

add_library(edge_vision_core STATIC
    src/config.cpp
    src/dmabuf_frame.cpp
    src/v4l2_capture.cpp
    src/mpp_encoder.cpp
    src/rga_preprocess.cpp
    src/zlm_streamer.cpp
    src/tracker.cpp
    src/npu_worker.cpp
    src/roi_fsm.cpp
    src/async_recorder.cpp
    src/audio_capture.cpp
    src/ipc_client.cpp
    src/pipeline.cpp
)
target_include_directories(edge_vision_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(edge_vision_core PRIVATE -Wall -Wextra -Werror)
target_link_libraries(edge_vision_core PUBLIC bytetrack pthread rt)

if(ENABLE_ALSA)
    target_compile_definitions(edge_vision_core PUBLIC HAVE_ALSA)
    target_link_libraries(edge_vision_core PUBLIC asound)
endif()
if(ENABLE_RKNN)
    find_path(RKNN_INCLUDE_DIR rknn_api.h
        HINTS /usr/include /usr/local/include)
    find_library(RKNN_LIB rknnrt
        HINTS /usr/lib /usr/lib/aarch64-linux-gnu /usr/local/lib)
    if(RKNN_INCLUDE_DIR AND RKNN_LIB)
        message(STATUS "RKNN runtime found: ${RKNN_LIB} (${RKNN_INCLUDE_DIR})")
        target_compile_definitions(edge_vision_core PUBLIC HAVE_RKNN)
        target_include_directories(edge_vision_core PUBLIC ${RKNN_INCLUDE_DIR})
        target_link_libraries(edge_vision_core PUBLIC ${RKNN_LIB})
    else()
        message(STATUS "ENABLE_RKNN=ON requested, but rknn_api.h/librknnrt not found on host; using Mock/Stub NPU pool")
    endif()
endif()
if(ENABLE_MPP)
    target_compile_definitions(edge_vision_core PUBLIC HAVE_RK_MPP)
    target_include_directories(edge_vision_core PUBLIC /usr/include/rockchip)
    target_link_libraries(edge_vision_core PUBLIC rockchip_mpp)
endif()
if(ENABLE_RGA)
    target_compile_definitions(edge_vision_core PUBLIC HAVE_RK_RGA)
    target_include_directories(edge_vision_core PUBLIC /usr/include/rga)
    target_link_libraries(edge_vision_core PUBLIC rga)
endif()
if(ENABLE_FFMPEG)
    target_compile_definitions(edge_vision_core PUBLIC HAVE_FFMPEG)
    target_link_libraries(edge_vision_core PUBLIC avformat avcodec avutil)
endif()
if(ENABLE_ZLM)
    target_compile_definitions(edge_vision_core PUBLIC HAVE_ZLM)
    target_include_directories(edge_vision_core PUBLIC /usr/local/include)
    target_link_directories(edge_vision_core PUBLIC /usr/local/lib)
    target_link_libraries(edge_vision_core PUBLIC mk_api)
endif()

add_executable(edge_vision src/main.cpp)
target_link_libraries(edge_vision PRIVATE edge_vision_core)

add_executable(test_edge_vision_core src/test_core.cpp)
target_link_libraries(test_edge_vision_core PRIVATE edge_vision_core)
