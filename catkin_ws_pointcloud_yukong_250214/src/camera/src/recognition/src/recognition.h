//
// Created by root on 5/23/22.
//

#ifndef RESNET_RECONGNITION_H
#define RESNET_RECONGNITION_H
#include "NvInfer.h"
#include "cuda_runtime_api.h"
#include "logging.h"
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <vector>
#include <chrono>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <math.h>
#include <algorithm>

static Logger gLogger;


#define CHECK(status) \
do\
{\
auto ret = (status);\
if (ret != 0)\
{\
std::cerr << "Cuda failure: " << ret << std::endl;\
abort();\
}\
} while (0)


//static const int INPUT_H = 96;
//static const int INPUT_W = 32;
//static const int OUTPUT_SIZE = 5;


class recognition {
public:
    recognition(std::string weight_path,int INPUT_H ,int INPUT_W,int OUTPUT_SIZE);

    ~recognition(){
        context->destroy();
        engine->destroy();
        runtime->destroy();
    };
    void load_weight(std::string weight_path);
    void  preProcess(std::string img_path);
    void  preProcess(cv::Mat frame);
    void doInference();
    void postProcess();

public:
    char *trtModelStream{nullptr};
    nvinfer1::IRuntime *runtime{nullptr};
    nvinfer1::ICudaEngine *engine{nullptr};
    nvinfer1::IExecutionContext *context{nullptr};



    const char *INPUT_BLOB_NAME = "data";
    const char *OUTPUT_BLOB_NAME = "prob";
    std::vector<float> mean_value{0.406, 0.456, 0.485};  // BGR
    std::vector<float> std_value{0.225, 0.224, 0.229};
    size_t size{0};
    //float data[3 * INPUT_H * INPUT_W];
    //float prob[OUTPUT_SIZE];
    int batchSize=1;
    int classid =0;
    float scores = 0;

    float* data;
    float* prob;
    int INPUT_H=96;
    int INPUT_W=32;
    int OUTPUT_SIZE=5;

};


#endif //RESNET_RECONGNITION_H
