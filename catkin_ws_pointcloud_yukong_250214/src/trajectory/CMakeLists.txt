cmake_minimum_required(VERSION 3.0.2)
project(trajectory)

# 设置C++14标准
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 设置Torch路径
#set(Torch_DIR "/data/libtorch/share/cmake/Torch")
set(Torch_DIR "/usr/local/lib/python3.8/dist-packages/torch/share/cmake/Torch")

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  common_msgs
  pcl_ros
  cv_bridge
)

find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Torch REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs common_msgs
)

# 指定所有目标的包含目录
include_directories(
  src
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${TORCH_INCLUDE_DIRS}
)

# 添加可视化器库
#add_library(trajectory_visualizer
#  src/trajectory_visualizer.cpp
#)

# 链接可视化器的依赖
#target_link_libraries(trajectory_visualizer
#  ${catkin_LIBRARIES}
#  ${PCL_LIBRARIES}
#  ${OpenCV_LIBS}
#  ${TORCH_LIBRARIES}
#)

# 主可执行文件
add_executable(trajectory 
  src/trajectory_pre.cpp
)

# 链接主可执行文件的依赖
target_link_libraries(trajectory
#  trajectory_visualizer
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  ${TORCH_LIBRARIES}
)

# 添加编译依赖
#add_dependencies(trajectory_visualizer ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(trajectory ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
