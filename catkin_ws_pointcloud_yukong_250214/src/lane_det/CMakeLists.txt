cmake_minimum_required(VERSION 3.19)
set(CMAKE_CXX_STANDARD 14)
add_compile_options(-std=c++14)
project(lane_det)
set(common_msgs_DIR /data/code/ros/lane/catkin_lane_det_libtorch/devel/share/common_msgs/cmake)


find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  roscpp
  rospy
  std_msgs
  pcl_ros
  common_msgs
)

find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES lane_det_pkg
#  CATKIN_DEPENDS cv_bridge image_transport roscpp rospy std_msgs
#  DEPENDS system_lib
)

include_directories(
  #include
  src
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}

)

#onnxruntime
#set(ONNXRUNTIME_ROOT_PATH /data/software/onnxruntime)
#set(ONNXRUNTIME_INCLUDE_DIRS ${ONNXRUNTIME_ROOT_PATH}/include/onnxruntime
#                             ${ONNXRUNTIME_ROOT_PATH}/onnxruntime
#                             ${ONNXRUNTIME_ROOT_PATH}/include/onnxruntime/core/session/)
#set(ONNXRUNTIME_LIB ${ONNXRUNTIME_ROOT_PATH}/build/Linux/Release/libonnxruntime.so)
#include_directories(${ONNXRUNTIME_INCLUDE_DIRS})

#set(Torch_DIR "/data/software/libtorch/share/cmake/Torch")
set(Torch_DIR "/usr/local/lib/python3.8/dist-packages/torch/share/cmake/Torch")
find_package(Torch REQUIRED)


#${Torch_INCLUDE_DIRS}

aux_source_directory(./src SRCS)
add_executable(lane_det ${SRCS})
add_dependencies(lane_det common_msgs_gencpp)
target_link_libraries(lane_det ${catkin_LIBRARIES} ${OpenCV_LIBS} ${ONNXRUNTIME_LIB} ${PCL_LIBRARIES} ${TORCH_LIBRARIES})
