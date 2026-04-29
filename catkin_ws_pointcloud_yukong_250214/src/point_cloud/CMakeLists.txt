cmake_minimum_required(VERSION 3.18)
project(point_cloud)
set(CMAKE_CXX_STANDARD 14)
## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)


set(common_msgs_DIR /data/code/ros/pointcloud/catkin_ws_pointcloud_1101_hongqi12/devel/share/common_msgs/cmake)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  roslib
  std_msgs
		sensor_msgs
		eigen_conversions
		jsk_recognition_msgs
		# jsk_rviz_plugins
		message_generation
		common_msgs


)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

add_message_files(
  DIRECTORY msg
  FILES gps.msg
  lidarobject.msg
  sensorlidar.msg
		Centroids.msg
		CloudCluster.msg
		CloudClusterArray.msg
		DetectedObject.msg
		DetectedObjectArray.msg
)








## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   std_msgs

		geometry_msgs
		sensor_msgs
		jsk_recognition_msgs

 )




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
#  LIBRARIES point_cloud
  CATKIN_DEPENDS roscpp std_msgs message_runtime
		geometry_msgs
		sensor_msgs
		jsk_recognition_msgs
#  DEPENDS system_lib
)



###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

find_package(CUDA REQUIRED)

#################### ros ##########################
include_directories(include ${catkin_INCLUDE_DIRS}) 


#########  pcl ####################
find_package(PCL 1.8.1 REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
FIND_PACKAGE( PCL REQUIRED COMPONENTS common io visualization )
add_definitions(${PCL_DEFINITIONS})


#########  OpenCV ####################
find_package(OpenCV)
include_directories(${OpenCV_INCLUDE_DIRS})


# xtenror
# find_package(xtensor REQUIRED)
# find_package(xtensor-blas REQUIRED)


set(arch ${CMAKE_HOST_SYSTEM_PROCESSOR})
if(${arch} STREQUAL "aarch64")
  # set(TENSORRT_ROOT         /root/.kiwi/lib/TensorRT-8.5.3.1-cuda11x)
  # set(CUDA_TOOLKIT_ROOT_DIR /root/.kiwi/lib/cuda-11.8)
elseif(${arch} STREQUAL "x86_64")
  set(TENSORRT_ROOT         /usr/local/include/TensorRT-8.5.3.1/)
  set(CUDA_TOOLKIT_ROOT_DIR /usr/local/cuda-11.0)
endif()

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-std=c++11 -Wextra -Wall -Wno-deprecated-declarations -O3")
# set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -gencode arch=compute_87,code=compute_87)
set(TENSORRT_INCLUDE ${TENSORRT_ROOT}/include)
set(TENSORRT_LIB     ${TENSORRT_ROOT}/lib)

find_package(CUDA REQUIRED)
if(${CMAKE_BUILD_TYPE} STREQUAL "Debug")
  message("Using Debug Mode")
  set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -g -G --ptxas-options=-v)
endif()






include_directories(
    ${CUDA_INCLUDE_DIRS}
    ${TENSORRT_INCLUDE}
    include/
    3rdparty/libspconv/include
    cluster/
)

link_directories(
	${TENSORRT_LIB}
	3rdparty/libspconv/lib/${arch}
)


file(GLOB_RECURSE SOURCE_FILES
    src/*.cu
    src/*.cpp

)

file(GLOB_RECURSE tracker_FILES
		tracker/*.h
		tracker/*.cpp
		)

file(GLOB_RECURSE cluster_FILES
#		cluster/*.h
#		cluster/*.cpp
		cluster/cluster.cpp
		cluster/euclidean_cluster.cpp
		cluster/grid_ground_filter.cpp
		)

cuda_add_executable(lidarmode test/detector.cpp  test/detector.h ${SOURCE_FILES} ${cluster_FILES}
#		cluster/cluster.cpp cluster/cluster.h cluster/globaldefine.h
#		cluster/euclidean_cluster.cpp cluster/euclidean_cluster.h
#		cluster/grid_ground_filter.cpp cluster/grid_ground_filter.h
		)
add_dependencies(lidarmode point_cloud_generate_messages_cpp)
add_dependencies(lidarmode common_msgs_gencpp)
target_link_libraries(lidarmode
    libnvinfer.so
    libnvonnxparser.so
	libspconv.so
	)




target_link_libraries(lidarmode ${catkin_LIBRARIES}
    ${PCL_COMMON_LIBRARIES}
 	${PCL_IO_LIBRARIES}
 	${PCL_LIBRARIES}
	# xtensor xtensor-blas
	${OpenCV_LIBRARIES}
)



#add_executable(cluster cluster/cluster.cpp cluster/cluster.h
#		cluster/euclidean_cluster.cpp cluster/euclidean_cluster.h
#		cluster/grid_ground_filter.cpp cluster/grid_ground_filter.h
#		cluster/main.cpp
#		cluster/sensorlidar.cpp cluster/sensorlidar.h
#		)
#add_dependencies(cluster point_cloud_generate_messages_cpp)
#add_dependencies(cluster common_msgs_gencpp)
### Declare a C++ library
#target_link_libraries(cluster ${catkin_LIBRARIES}
#		${PCL_COMMON_LIBRARIES}
#		${PCL_IO_LIBRARIES}
#		${PCL_LIBRARIES}
#		xtensor xtensor-blas
#		${OpenCV_LIBRARIES}
#		)





# add_executable(listener test/listener.cpp test/listener.h)
# add_dependencies(listener point_cloud_generate_messages_cpp)
# add_dependencies(listener common_msgs_gencpp)
# ## Declare a C++ library
# target_link_libraries(listener
#         ${catkin_LIBRARIES}
# 		${OpenCV_LIBRARIES}
#         )


add_executable(listener2 test/listener2.cpp test/listener2.h)
add_dependencies(listener2 point_cloud_generate_messages_cpp)
add_dependencies(listener2 common_msgs_gencpp)
## Declare a C++ library
target_link_libraries(listener2
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}
)

add_executable(sensorobjectsviewer test/sensorobjectsviewer.cpp test/sensorobjectsviewer.h)
add_dependencies(sensorobjectsviewer point_cloud_generate_messages_cpp)
add_dependencies(sensorobjectsviewer common_msgs_gencpp)
## Declare a C++ library
target_link_libraries(sensorobjectsviewer
    ${catkin_LIBRARIES}
    ${OpenCV_LIBRARIES}
)

# add_executable(car test/show_car.cpp)
# target_link_libraries(car ${catkin_LIBRARIES})

#
# include_directories(include/tracker/)
# add_executable(track
#         tracker/KalmanFilter.cpp
#         tracker/SORT.cpp
#         tracker/box_ops.cpp
#         tracker/Hungarian.cpp
#         tracker/km.cpp
#         test/track.cpp)


# add_dependencies(track point_cloud_generate_messages_cpp)
# #set_target_properties(Sort-tracker PROPERTIES CUDA_SEPARABLE_COMPILATION ON)
# target_include_directories(track PRIVATE ${EIGEN3_INCLUDE_DIR} ${xtensor_INCLUDE_DIRS} ${xblas_INCLUDE_DIRS} )
# target_link_libraries(track  -lpthread -lm
#         #/usr/lib/x86_64-linux-gnu/libz.so
#         xtensor xtensor-blas ${catkin_LIBRARIES}
#         )




# add_executable(fusing fusing/fusing.cpp fusing/fusing.h)
# add_dependencies(fusing point_cloud_generate_messages_cpp)
# add_dependencies(fusing common_msgs_gencpp)
# ## Declare a C++ library
# target_link_libraries(fusing
# 		${catkin_LIBRARIES}
# 		${OpenCV_LIBRARIES}
# 		)






