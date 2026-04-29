//
// Created by root on 5/23/22.
//

#include "recognition.h"

recognition::recognition(std::string weight_path ,int H ,int W ,int OUT_SIZE){
    INPUT_H=H;
    INPUT_W=W;
    OUTPUT_SIZE=OUT_SIZE;
    //std::cout <<  OUT_SIZE << " " << weight_path << std::endl;
    data = new float [3 * INPUT_H * INPUT_W];
    prob = new float [OUTPUT_SIZE];
    load_weight(weight_path);
    runtime = nvinfer1::createInferRuntime(gLogger);
    assert(runtime != nullptr);
    engine = runtime->deserializeCudaEngine(trtModelStream, size, nullptr);
    assert(engine != nullptr);
    context = engine->createExecutionContext();
    assert(context != nullptr);
    delete[] trtModelStream;

};
void recognition::load_weight(std::string weight_path){

    std::ifstream file(weight_path, std::ios::binary);
    if (file.good()) {
        file.seekg(0, file.end);
        size = file.tellg();
        file.seekg(0, file.beg);
        trtModelStream = new char[size];
        assert(trtModelStream);
        file.read(trtModelStream, size);
        file.close();
    }
    std::cout << weight_path << std::endl;
    assert(("recognition weight_path is not exists", size > 0));
    std::cout <<"load recognition weight successful " << std::endl;

}


void recognition::preProcess(std::string imgPath) {
    cv::Mat img = cv::imread(imgPath);
    cv::Mat src_img;
    cv::cvtColor(img, src_img, cv::COLOR_BGR2RGB);
    cv::resize(src_img, src_img, cv::Size(INPUT_W, INPUT_H));
    int count = 0;
    for (int i = 0; i < INPUT_H; i++) {
        uchar *uc_pixel = src_img.data + i * src_img.step;
        for (int j = 0; j < INPUT_W; j++) {//bgr存放
            //uchar *uc_pixel = src_img.data + i * src_img.step +j;
            data[count] = uc_pixel[0] / 255.;
            data[count + src_img.rows * src_img.cols] = uc_pixel[1] / 255. ;
            data[count + 2 * src_img.rows * src_img.cols] = uc_pixel[2] / 255.;
            //            data[count] = (uc_pixel[0] / 255. - mean_value[0]) / std_value[0];
            //            data[count + src_img.rows * src_img.cols] = (uc_pixel[1] / 255. - mean_value[1]) / std_value[1];
            //            data[count + 2 * src_img.rows * src_img.cols] = (uc_pixel[2] / 255. - mean_value[2]) / std_value[2];

            uc_pixel += 3;
            count++;
        }
    }
}
void recognition::preProcess(cv::Mat imgs) {

    assert(imgs.empty()!=1);
    cv::Mat simg = imgs.clone();
    cv::Mat src_img;
    //std::cout << "########################################" << std::endl;
    cv::cvtColor(simg, src_img, cv::COLOR_BGR2RGB);
    cv::resize(src_img, src_img, cv::Size(INPUT_W, INPUT_H));
    int count = 0;
    for (int i = 0; i < INPUT_H; i++) {
        uchar *uc_pixel = src_img.data + i * src_img.step;
        for (int j = 0; j < INPUT_W; j++) {//bgr存放
            //uchar *uc_pixel = src_img.data + i * src_img.step +j;
            data[count] = uc_pixel[0] / 255.;
            data[count + src_img.rows * src_img.cols] = uc_pixel[1] / 255. ;
            data[count + 2 * src_img.rows * src_img.cols] = uc_pixel[2] / 255.;
            //            data[count] = (uc_pixel[0] / 255. - mean_value[0]) / std_value[0];
            //            data[count + src_img.rows * src_img.cols] = (uc_pixel[1] / 255. - mean_value[1]) / std_value[1];
            //            data[count + 2 * src_img.rows * src_img.cols] = (uc_pixel[2] / 255. - mean_value[2]) / std_value[2];

            uc_pixel += 3;
            count++;
        }
    }
}

void recognition::doInference() {

    const nvinfer1::ICudaEngine &engine = context->getEngine();
    // Pointers to input and output device buffers to pass to engine.
    // Engine requires exactly IEngine::getNbBindings() number of buffers.
    assert(engine.getNbBindings() == 2);
    void *buffers[2];

    // In order to bind the buffers, we need to know the names of the input and output tensors.
    // Note that indices are guaranteed to be less than IEngine::getNbBindings()
    const int inputIndex = engine.getBindingIndex(INPUT_BLOB_NAME);
    const int outputIndex = engine.getBindingIndex(OUTPUT_BLOB_NAME);

    // Create GPU buffers on device
    CHECK(cudaMalloc(&buffers[inputIndex], batchSize * 3 * INPUT_H * INPUT_W * sizeof(float)));
    CHECK(cudaMalloc(&buffers[outputIndex], batchSize * OUTPUT_SIZE * sizeof(float)));

    // Create stream
    cudaStream_t stream;
    CHECK(cudaStreamCreate(&stream));

    // DMA input batch data to device, infer on the batch asynchronously, and DMA output back to host
    CHECK(cudaMemcpyAsync(buffers[inputIndex], data, batchSize * 3 * INPUT_H * INPUT_W * sizeof(float),
                          cudaMemcpyHostToDevice, stream));
    context->enqueue(batchSize, buffers, stream, nullptr);
    CHECK(cudaMemcpyAsync(prob, buffers[outputIndex], batchSize * OUTPUT_SIZE * sizeof(float), cudaMemcpyDeviceToHost,
                          stream));
    cudaStreamSynchronize(stream);

    // Release stream and buffers
    cudaStreamDestroy(stream);
    CHECK(cudaFree(buffers[inputIndex]));
    CHECK(cudaFree(buffers[outputIndex]));
}

void recognition::postProcess(){

        double total=0;
        double MAX=prob[0];
        //std::cout<< prob[0] << std::endl;
        classid = 0;
        for(int i=1 ;i<OUTPUT_SIZE;i++)
        {
            //std::cout<< prob[i]<< std::endl;
            if (MAX<prob[i]){
                classid = i;
                MAX = prob[i];
            }
        }
        //for(auto x:prob)
        //{
        //    total+=exp(x-MAX);
        //}
        for(int i=0 ;i<OUTPUT_SIZE;i++)
        {
            total+=exp(prob[i]-MAX);
        }

        scores =  exp(MAX-MAX)/total;
        memset( prob, -1, sizeof(prob));
        memset( data, -1, sizeof(data));
}