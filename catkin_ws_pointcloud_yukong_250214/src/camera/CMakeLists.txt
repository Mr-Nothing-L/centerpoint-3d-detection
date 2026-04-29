cmake_minimum_required(VERSION 3.19)
set(CMAKE_CXX_STANDARD 14)
add_compile_options(-std=c++14)
project(camera)
set(CMAKE_CXX_FLAGS "-O3")
#set(CMAKE_CXX_FLAGS -DCMAKE_CONFIGURATION_TYPES=Release)
## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)
#set(CMAKE_BUILD_TYPE  "Debug")
## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages

set(common_msgs_DIR /data/hc/catkin_traffic230914_hongqi/devel/share/common_msgs/cmake)
find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  roscpp
  sensor_msgs
  std_msgs
  message_generation

        eigen_conversions
        jsk_recognition_msgs
        jsk_rviz_plugins
        common_msgs
)


find_package(OpenCV REQUIRED)


## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
 add_message_files(
   DIRECTORY msg
   FILES
   cameraobject.msg
   sensorcamera.msg
 )

#add_message_files(
#        DIRECTORY msg
#        FILES cameraobject.msg
#        sensorcamera.msg
#)
generate_messages(
        DEPENDENCIES
        std_msgs

        geometry_msgs
        sensor_msgs
        jsk_recognition_msgs
)

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#   sensor_msgs#   std_msgs
# )

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES camera
   CATKIN_DEPENDS cv_bridge
        image_transport
        roscpp
        sensor_msgs
        std_msgs

        message_runtime
        geometry_msgs
        jsk_recognition_msgs

#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations






###torch
#set(Torch_DIR "/usr/local/lib/python3.6/dist-packages/torch/share/cmake/Torch")
#set(Torch_DIR "/opt/conda/lib/python3.6/site-packages/torch/share/cmake/Torch")
#set(Torch_DIR "/data/software/libtorch/share/cmake/Torch")
set(Torch_DIR "/usr/local/lib/python3.8/dist-packages/torch/share/cmake/Torch")
#set(Torch_DIR "/data/libtorch/share/cmake/Torch") 

find_package(Torch REQUIRED)


include_directories(
        # include
        ${catkin_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
        ${Torch_INCLUDE_DIRS}
)

## cuda & cudnn
find_package(CUDA REQUIRED)
set(CUDA_TOOLKIT_ROOT_DIR "/usr/local/cuda")
get_filename_component(CUDA_TOOLKIT_ROOT_DIR "${CUDA_TOOLKIT_ROOT_DIR}" DIRECTORY)
get_filename_component(CUDA_TOOLKIT_ROOT_DIR "${CUDA_TOOLKIT_ROOT_DIR}" DIRECTORY)
set(CUDA_LIB_PATH_HINTS "${CUDA_TOOLKIT_ROOT_DIR}/lib64")
find_library(CUDA_CUDART NAMES cudart HINTS ${CUDA_LIB_PATH_HINTS})
find_library(CUDA_CUBLAS NAMES cublas HINTS ${CUDA_LIB_PATH_HINTS})
torch_cuda_get_nvcc_gencode_flag(NVCC_FLAGS_EXTRA)
string (REPLACE ";" " " NVCC_FLAGS_EXTRA_STR "${NVCC_FLAGS_EXTRA}")
set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} ${NVCC_FLAGS_EXTRA_STR}")
include_directories(/usr/local/include)
include_directories(/usr/local/cuda/include)
include_directories(/usr/include)
link_directories(/usr/local/cuda/lib64)
include_directories(/usr/include/x86_64-linux-gnu/)
link_directories(/usr/lib/x86_64-linux-gnu/)

include_directories("src/recognition/")
add_subdirectory(src/recognition)

include_directories("src/detector/")
add_subdirectory(src/detector)

add_executable(traffic src/trafficlight.cpp src/trafficlight.h src/main.cpp src/calculatedis.cpp)
#message("-----------------------------------------catkin_INCLUDE_DIRS:   ${catkin_INCLUDE_DIRS}")
#message("-----------------------------------------${TORCH_LIBRARIES}")
#message("-----------------------------------------OpenCV_INCLUDE_DIRS    ${OpenCV_INCLUDE_DIRS}")
#message("-----------------------------------------OpenCV_LIBS:        ${OpenCV_LIBS}")


add_dependencies(traffic camera_generate_messages_cpp)
add_dependencies(traffic common_msgs_gencpp)
#target_link_libraries(yolo  ${catkin_LIBRARIES}  ${OpenCV_LIBS}  ${OpenCV_INCLUDE_DIRS} ${TORCH_LIBRARIES})
target_link_libraries(traffic
        ${catkin_LIBRARIES}
        ${OpenCV_LIBS}
        ${OpenCV_INCLUDE_DIRS}
        ${TORCH_LIBRARIES}
        recognition
        detector
        yaml-cpp
        )
#add_executable(camerashow src/camerashow.cpp src/camerashow.h)
#add_dependencies(camerashow camera_generate_messages_cpp)
#target_link_libraries(camerashow ${catkin_LIBRARIES} ${OpenCV_LIBS} ${OpenCV_INCLUDE_DIRS} ${TORCH_LIBRARIES})

