#include "yolo.h"
int main(int argc, char* argv[])
{
    YOLO detector("../coco.names","../weights/yolov5s.torchscript.pt");
    cv::Mat frame = cv::imread("../test_data/zidane.jpg");
    std::vector<object2d> output;
    for(int i=0;i<1;i++){
        auto t1 = std::chrono::steady_clock::now();
        auto input = detector.image_processing(frame);
        detector.DoInference(input,output);
        auto t2 = std::chrono::steady_clock::now();
        double vox = std::chrono::duration<double, std::milli>(t2 - t1).count();
        printf(" yolo detector time %.4f ms\n", vox);
        detector.show(frame,output);
    }

    return 0;
}