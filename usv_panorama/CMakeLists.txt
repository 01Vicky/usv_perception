cmake_minimum_required(VERSION 3.8)
project(usv_panorama)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(nlohmann_json QUIET)

# RTSP 录制复用采集节点的 H264Streamer 源码；本机没有 GStreamer 开发包时自动关闭。
find_package(PkgConfig QUIET)
set(PANO_RECORD_AVAILABLE OFF)
if(PkgConfig_FOUND)
  pkg_check_modules(GSTREAMER QUIET
    gstreamer-1.0 gstreamer-app-1.0 gstreamer-rtsp-1.0)
  if(GSTREAMER_FOUND)
    set(PANO_RECORD_AVAILABLE ON)
  endif()
endif()
option(USV_PANORAMA_RECORD "Build RTSP recording support" ${PANO_RECORD_AVAILABLE})

set(PANO_SOURCES src/panorama_node.cpp)
if(USV_PANORAMA_RECORD)
  list(APPEND PANO_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/../usv_vision_gmsl_cpp/src/h264_streamer.cpp)
endif()
set(PANO_CUDA OFF)
option(USV_PANORAMA_CUDA "Build the CUDA stitcher" ON)
if(USV_PANORAMA_CUDA)
  include(CheckLanguage)
  if(NOT DEFINED CMAKE_CUDA_COMPILER)
    foreach(cuda_nvcc
        /usr/local/cuda/bin/nvcc
        /usr/local/cuda-12.6/bin/nvcc
        /usr/local/cuda-12/bin/nvcc)
      if(EXISTS "${cuda_nvcc}")
        set(CMAKE_CUDA_COMPILER "${cuda_nvcc}")
        break()
      endif()
    endforeach()
  endif()
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    find_package(CUDAToolkit REQUIRED)
    set(CMAKE_CUDA_ARCHITECTURES 87)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    add_compile_definitions(USV_PANORAMA_CUDA)
    list(APPEND PANO_SOURCES src/stitch_cuda.cu)
    set(PANO_CUDA ON)
  else()
    message(WARNING "CUDA not found: usv_panorama will build CPU-only")
  endif()
endif()

add_executable(panorama_node ${PANO_SOURCES})
target_include_directories(panorama_node PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${ament_index_cpp_INCLUDE_DIRS}
  ${std_srvs_INCLUDE_DIRS}
)
target_compile_options(panorama_node PRIVATE
  $<$<COMPILE_LANGUAGE:CXX>:-O3;-pthread>
  $<$<COMPILE_LANGUAGE:CUDA>:-O3>
)
target_link_libraries(panorama_node
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${std_msgs_LIBRARIES}
  ${ament_index_cpp_LIBRARIES}
  ${std_srvs_LIBRARIES}
  ${OpenCV_LIBS}
)
if(USV_PANORAMA_RECORD)
  target_compile_definitions(panorama_node PRIVATE USV_PANORAMA_RECORD)
  target_include_directories(panorama_node PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../usv_vision_gmsl_cpp/include
    ${GSTREAMER_INCLUDE_DIRS}
  )
  target_compile_options(panorama_node PRIVATE ${GSTREAMER_CFLAGS_OTHER})
  target_link_libraries(panorama_node ${GSTREAMER_LIBRARIES})
endif()
if(PANO_CUDA)
  target_include_directories(panorama_node PRIVATE ${CUDAToolkit_INCLUDE_DIRS})
  target_link_libraries(panorama_node CUDA::cudart)
endif()
if(nlohmann_json_FOUND)
  target_link_libraries(panorama_node nlohmann_json::nlohmann_json)
endif()

install(TARGETS panorama_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config profiles launch docs
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS
  tools/selfcal/run_selfcal.sh
  tools/selfcal/capture_triplets.py
  tools/selfcal/panorama_selfcal.py
  tools/selfcal/brightness_stats.py
  DESTINATION share/${PROJECT_NAME}/tools/selfcal)
install(FILES
  tools/selfcal/README.md
  tools/selfcal/requirements.txt
  DESTINATION share/${PROJECT_NAME}/tools/selfcal)

ament_package()
