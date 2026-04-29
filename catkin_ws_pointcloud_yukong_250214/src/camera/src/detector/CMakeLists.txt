aux_source_directory(. LIB_detector)
#project(yolov5)

#set(CMAKE_CXX_STANDARD 14)
#set(CMAKE_CXX_STANDARD_REQUIRED TRUE)


#find_package(Torch REQUIRED)
#set(ALL_LIBS ${TORCH_LIBRARIES})
#find_package(OpenCV REQUIRED)



#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
#include_directories(${OpenCV_INCLUDE_DIRS})
#target_include_directories( ${OpenCV_INCLUDE_DIRS})

# cuda & cudnn
#find_package(CUDA REQUIRED)
#set(CUDA_TOOLKIT_ROOT_DIR "/usr/local/cuda")
#get_filename_component(CUDA_TOOLKIT_ROOT_DIR "${CUDA_TOOLKIT_ROOT_DIR}" DIRECTORY)
#get_filename_component(CUDA_TOOLKIT_ROOT_DIR "${CUDA_TOOLKIT_ROOT_DIR}" DIRECTORY)
#set(CUDA_LIB_PATH_HINTS "${CUDA_TOOLKIT_ROOT_DIR}/lib64")
#find_library(CUDA_CUDART NAMES cudart HINTS ${CUDA_LIB_PATH_HINTS})
#find_library(CUDA_CUBLAS NAMES cublas HINTS ${CUDA_LIB_PATH_HINTS})
#torch_cuda_get_nvcc_gencode_flag(NVCC_FLAGS_EXTRA)
#string (REPLACE ";" " " NVCC_FLAGS_EXTRA_STR "${NVCC_FLAGS_EXTRA}")
#set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} ${NVCC_FLAGS_EXTRA_STR}")
include_directories(/usr/local/include)
include_directories(/usr/local/cuda/include)
link_directories(/usr/local/cuda/lib64)
include_directories(/usr/include/x86_64-linux-gnu/)
link_directories(/usr/lib/x86_64-linux-gnu/)

add_library(detector yolo.cpp yolo.h)
#target_link_libraries(example-app  -lgflags  spconv_cpp util "${TORCH_LIBRARIES}" ${OpenCV_LIBS} ${PCL_COMMON_LIBRARIES} ${PCL_IO_LIBRARIES} ${PCL_LIBRARIES})
target_link_libraries(detector  ${TORCH_LIBRARIES} ${OpenCV_LIBRARIES})
#set_property(TARGET detector PROPERTY CXX_STANDARD 14)
