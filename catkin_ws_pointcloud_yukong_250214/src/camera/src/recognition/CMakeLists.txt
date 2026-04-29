aux_source_directory(. LIB_recognition)
#project(recognition)

#add_definitions(-std=c++11)
#option(CUDA_USE_STATIC_CUDA_RUNTIME OFF)
#set(CMAKE_CXX_STANDARD 11)
#set(CMAKE_BUILD_TYPE Debug)
##
## include and link dirs of cuda and tensorrt, you need adapt them if yours are different

#find_package(CUDA REQUIRED)
#set(CUDA_TOOLKIT_ROOT_DIR "/usr/local/cuda")
#get_filename_component(CUDA_TOOLKIT_ROOT_DIR "${CUDA_TOOLKIT_ROOT_DIR}" DIRECTORY)
#get_filename_component(CUDA_TOOLKIT_ROOT_DIR "${CUDA_TOOLKIT_ROOT_DIR}" DIRECTORY)
#set(CUDA_LIB_PATH_HINTS "${CUDA_TOOLKIT_ROOT_DIR}/lib64")
#find_library(CUDA_CUDART NAMES cudart HINTS ${CUDA_LIB_PATH_HINTS})
#find_library(CUDA_CUBLAS NAMES cublas HINTS ${CUDA_LIB_PATH_HINTS})
##torch_cuda_get_nvcc_gencode_flag(NVCC_FLAGS_EXTRA)
#string (REPLACE ";" " " NVCC_FLAGS_EXTRA_STR "${NVCC_FLAGS_EXTRA}")
#set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} ${NVCC_FLAGS_EXTRA_STR}")




####opencv
#find_package(OpenCV 3 REQUIRED)
##
##include_directories(src)
### cuda
include_directories(/usr/local/cuda/include)
link_directories(/usr/local/cuda/lib64)
##/usr/local/cuda-11.0/targets/x86_64-linux/include/cuda_runtime.h
##
#### tensorrt
include_directories(/usr/include/x86_64-linux-gnu/)
link_directories(/usr/lib/x86_64-linux-gnu/)
#
#

add_library(recognition  ${LIB_recognition} src/recognition.h src/recognition.cpp)
target_link_libraries(recognition nvinfer)
target_link_libraries(recognition cudart nvonnxparser)
#target_link_libraries(recognition ${OpenCV_LIBS}) # link











