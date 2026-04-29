//
// Created by root on 5/23/22.
//
#include "recognition.h"


int main(int argc, char **argv) {

    recognition model;
    // Run inference
    for (int i = 0; i < 10; i++) {
        auto start = std::chrono::system_clock::now();
        model.preProcess("/data/code/image/resnet/2.png");
        model.doInference();
        model.postProcess();
        auto end = std::chrono::system_clock::now();
        std::cout << "recognition Time: " << std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count() << "ms" << std::endl;
        //std::cout<< " class: "<<model.classid << " scores: " << model.scores<< std::endl;
    }
    return 0;
}

