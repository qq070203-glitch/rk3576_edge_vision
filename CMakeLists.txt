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
    src/audio_jitter_buffer.cpp
    src/av_sync.cpp
    src/ipc_client.cpp
    src/pipeline.cpp
)
target_include_directories(edge_vision_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(edge_vision_core PRIVATE -Wall -Wextra -Werror)
target_link_libraries(edge_vision_core PUBLIC bytetrack pthread rt)

if(ENABLE_ALSA)
    find_path(ALSA_INCLUDE_DIR alsa/asoundlib.h
        HINTS /usr/include /usr/local/include)
    find_library(ALSA_LIB asound
        HINTS /usr/lib /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE} /usr/local/lib)
    if(ALSA_INCLUDE_DIR AND ALSA_LIB)
        message(STATUS "ALSA library found: ${ALSA_LIB} (${ALSA_INCLUDE_DIR})")
        target_compile_definitions(edge_vision_core PUBLIC HAVE_ALSA)
        target_include_directories(edge_vision_core PUBLIC ${ALSA_INCLUDE_DIR})
        target_link_libraries(edge_vision_core PUBLIC ${ALSA_LIB})
    else()
        message(STATUS "ENABLE_ALSA=ON requested, but alsa/asoundlib.h or libasound not found; using degraded silence/mock audio path")
    endif()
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
    set(_SYS_LIB_DIR "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}")
    set(_SYS_INC_DIR "/usr/include/${CMAKE_LIBRARY_ARCHITECTURE}")
    find_path(FFMPEG_INCLUDE_DIR libavformat/avformat.h
        HINTS "${_SYS_INC_DIR}" /usr/include
        NO_DEFAULT_PATH
    )
    find_library(AVFORMAT_LIB avformat
        HINTS "${_SYS_LIB_DIR}" /usr/lib
        NO_DEFAULT_PATH
    )
    find_library(AVCODEC_LIB avcodec
        HINTS "${_SYS_LIB_DIR}" /usr/lib
        NO_DEFAULT_PATH
    )
    find_library(AVUTIL_LIB avutil
        HINTS "${_SYS_LIB_DIR}" /usr/lib
        NO_DEFAULT_PATH
    )
    if(FFMPEG_INCLUDE_DIR AND AVFORMAT_LIB AND AVCODEC_LIB AND AVUTIL_LIB)
        message(STATUS "FFmpeg (isolated system libav*): ${AVFORMAT_LIB}; ${AVCODEC_LIB}; ${AVUTIL_LIB}")
        target_compile_definitions(edge_vision_core PUBLIC HAVE_FFMPEG)
        target_include_directories(edge_vision_core SYSTEM PUBLIC "${FFMPEG_INCLUDE_DIR}")
        target_link_libraries(edge_vision_core PUBLIC "${AVFORMAT_LIB}" "${AVCODEC_LIB}" "${AVUTIL_LIB}")
        set(EDGE_VISION_FFMPEG_RPATH "${_SYS_LIB_DIR}")
    else()
        message(STATUS "ENABLE_FFMPEG=ON requested, but system libavformat/libavcodec/libavutil not found; using Stub recorder")
    endif()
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
enable_testing()
add_test(NAME edge_vision_core_tests
    COMMAND test_edge_vision_core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(bench_audio_jb src/bench_audio_jb.cpp)
target_link_libraries(bench_audio_jb PRIVATE edge_vision_core)
target_compile_options(bench_audio_jb PRIVATE -Wall -Wextra -Werror)

if(EDGE_VISION_FFMPEG_RPATH)
    # Use DT_RPATH (--disable-new-dtags) so transitive dependencies of libavformat
    # (libavcodec.so / libavutil.so) resolve to system /usr/lib/<arch> instead of
    # conflicting /usr/local/lib/<arch>/libavcodec.so.60, while keeping /usr/local/lib for libmk_api.
    foreach(_tgt edge_vision test_edge_vision_core)
        set_target_properties(${_tgt} PROPERTIES
            BUILD_RPATH "${EDGE_VISION_FFMPEG_RPATH};/usr/local/lib"
            INSTALL_RPATH "${EDGE_VISION_FFMPEG_RPATH};/usr/local/lib"
        )
        target_link_options(${_tgt} PRIVATE "-Wl,--disable-new-dtags")
    endforeach()
endif()
