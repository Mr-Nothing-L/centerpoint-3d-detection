//
// Created by root on 3/9/22.
//
#ifndef YOLOV5_YOLO_H
#define YOLOV5_YOLO_H

#include <opencv2/opencv.hpp>
#include <torch/script.h>
#include <torch/torch.h>
#include <algorithm>
#include <iostream>
#include <time.h>

struct object2d{
    int x;  //(left,top)
    int y;
    int w;
    int h;
    int id=0;
    float score;
    int classID;
};

class YOLO{
public:
    YOLO(){};
    YOLO(std::string class_path,std::string model_path);
    std::vector<torch::Tensor> non_max_suppression(torch::Tensor preds);
    void loadclassfile(std::string class_path);
    std::vector<torch::jit::IValue> image_processing(cv::Mat frame);
    void DoInference(std::vector<torch::jit::IValue> input,std::vector<object2d> &result);
    void show(cv::Mat frame,std::vector<object2d> result);
    void show2(cv::Mat frame,std::vector<object2d> result,std::string save_path);
    cv::Mat showlight(cv::Mat frame ,std::vector<object2d> result);
    void print(std::vector<object2d> result);
    std::vector<float> LetterboxImage(const cv::Mat& src, cv::Mat& dst, const cv::Size& out_size);
    std::vector<std::string> classnames;
    torch::jit::script::Module module;
    torch::DeviceType device_type = at::kCPU;// 定义设备类型
    void saverults(std::string name_path,std::vector<object2d> result);

private:
    float original_img_w;
    float original_img_h;
    int w = 640;
    int h = 640;
    float score_thresh = 0.4;
    float iou_thresh = 0.1;
    bool half_=0;
    std::vector<float> pad_info;
};


#endif //YOLOV5_YOLO_H

