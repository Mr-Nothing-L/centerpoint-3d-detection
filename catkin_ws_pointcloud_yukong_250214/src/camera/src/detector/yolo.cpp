//
// Created by root on 3/9/22.
//
#include "yolo.h"

YOLO::YOLO(std::string class_path,std::string model_path){

    loadclassfile(class_path);
    if (torch::cuda::is_available()){
        device_type = at::kCUDA;
        //std::cout << "cuda is ok" << std::endl;
    }
    module = torch::jit::load(model_path);  //best.torchscript3.pt//yolov5x.torchscript.pt
    module.to(device_type); // ģ�ͼ�����GPU
    if (half_) {
        module.to(torch::kHalf);
    }
    module.eval();
    std::cout << "load detector weight successful" << std::endl;
}

void YOLO::loadclassfile(std::string class_path){
    std::ifstream f(class_path);
    std::string name = "";
    while (std::getline(f, name))
    {
        classnames.push_back(name);
    }
    assert(classnames.size() > 0);
}


std::vector<float> YOLO::LetterboxImage(const cv::Mat& src, cv::Mat& dst, const cv::Size& out_size) {
    auto in_h = static_cast<float>(src.rows);
    auto in_w = static_cast<float>(src.cols);
    float out_h = out_size.height;
    float out_w = out_size.width;

    float scale = std::min(out_w / in_w, out_h / in_h);

    int mid_h = static_cast<int>(in_h * scale);
    int mid_w = static_cast<int>(in_w * scale);

    cv::resize(src, dst, cv::Size(mid_w, mid_h));

    int top = (static_cast<int>(out_h) - mid_h) / 2;
    int down = (static_cast<int>(out_h)- mid_h + 1) / 2;
    int left = (static_cast<int>(out_w)- mid_w) / 2;
    int right = (static_cast<int>(out_w)- mid_w + 1) / 2;

    cv::copyMakeBorder(dst, dst, top, down, left, right, cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));

    std::vector<float> pad_info{static_cast<float>(left), static_cast<float>(top), scale};
    return pad_info;
}




std::vector<torch::jit::IValue> YOLO::image_processing(cv::Mat frame){

    assert(frame.empty()!=1);
    original_img_w = frame.cols ;
    original_img_h = frame.rows ;

    cv::Mat img_input = frame.clone();
    //std::cout <<"img.size " << img_input.size << std::endl;
    pad_info = LetterboxImage(frame, img_input, cv::Size(640, 640));
    //std::cout <<"img.size " << img_input.size << std::endl;

    cv::cvtColor(img_input, img_input, cv::COLOR_BGR2RGB);  // BGR -> RGB
    img_input.convertTo(img_input, CV_32FC3, 1.0f / 255.0f);  // normalization 1/255
    auto tensor_img = torch::from_blob(img_input.data, {1, img_input.rows, img_input.cols, img_input.channels()}).to(device_type);
    tensor_img = tensor_img.permute({0, 3, 1, 2}).contiguous();  // BHWC -> BCHW (Batch, Channel, Height, Width)
    if (half_) {
        tensor_img = tensor_img.to(torch::kHalf);
    }

    std::vector<torch::jit::IValue> inputs;
    inputs.emplace_back(tensor_img);
    return inputs;
}

void YOLO::DoInference(std::vector<torch::jit::IValue> inputs,std::vector<object2d> &result){
    torch::jit::IValue output = module.forward(inputs);
    auto preds = output.toTuple()->elements()[0].toTensor();
    std::vector<torch::Tensor> dets = non_max_suppression(preds);
    const float pad_w = pad_info[0];
    const float pad_h = pad_info[1];
    const float scale = pad_info[2];
    //std::cout << pad_w << " "<< pad_h << " " << scale << " " <<std::endl;
    if (dets.size() > 0)
    {
        for (size_t i = 0; i < dets[0].sizes()[0]; ++i)
        {
            object2d object;
            //std::cout<<"######### " << i<<std::endl;
            //float left = dets[0][i][0].item().toFloat() * original_img_w / w ;
            //float top = dets[0][i][1].item().toFloat() * original_img_h / h;
            //float right = dets[0][i][2].item().toFloat() * original_img_w / w;
            //float bottom = dets[0][i][3].item().toFloat() * original_img_h / h;

            float left = (dets[0][i][0].item().toFloat()- pad_w) /scale  ;
            float top = (dets[0][i][1].item().toFloat()- pad_h) / scale ;
            float right = (dets[0][i][2].item().toFloat() - pad_w) /scale ;
            float bottom = (dets[0][i][3].item().toFloat() - pad_h) / scale ;

            object.score = dets[0][i][4].item().toFloat();
            object.classID = dets[0][i][5].item().toInt();
            object.x = (int) left;
            object.w = right - left;

            object.y = (int) top;
            object.h = bottom - top;

            /// 为了保证输出的框为640*480的大小，同时需要保持640*640的输入 ///////////////
            //object.y = object.y * 480/640.0 ;
            //object.h = object.h * 480/640.0;
            ///////////////////////////////////////////////////////////////
            result.push_back(object);
        }
    }
}


void YOLO::show(cv::Mat frame ,std::vector<object2d> result){
    int objectsize = result.size();
    if(objectsize <1){
        std::cout << "no object"<< std::endl;
    }
    for(int i=0;i<objectsize;i++){
        object2d object=result[i];
        std::cout << object.x << " "<<object.y << " " << object.w << " " << object.h << " " << classnames[object.classID] <<std::endl;
        cv::rectangle(frame, cv::Rect(object.x, object.y, object.w, object.h), cv::Scalar(0, 255, 0), 2);
        std::string text = classnames[object.classID] + ": " + cv::format("%.2f", object.score);
        int lensize = text.length();
        cv::rectangle(frame, cv::Rect(object.x, object.y, object.w - lensize*2, 20), cv::Scalar(0, 255, 0), -1, cv::LINE_AA);  // filled
        cv::putText(frame,
                    text,
                    cv::Point(object.x + 5, object.y+18),   // Coordinates
                    cv::FONT_HERSHEY_COMPLEX_SMALL,  // Font
                    1.0,                             // Scale. 2.0 = 2x bigger
                    cv::Scalar(255, 255, 255));      // BGR Color

    }
    cv::imshow("", frame);
    cv::waitKey();
}

cv::Mat YOLO::showlight(cv::Mat frame ,std::vector<object2d> result){

    int objectsize = result.size();
    if(objectsize <1){
        std::cout << "no object"<< std::endl;
    }
    for(int i=0;i<objectsize;i++){
        object2d object=result[i];
        if (object.classID!=9)  continue;
        std::cout << object.x << " "<<object.y << " " << object.w << " " << object.h << " " << classnames[object.classID] <<std::endl;
        cv::rectangle(frame, cv::Rect(object.x, object.y, object.w, object.h), cv::Scalar(0, 255, 0), 2);
        std::string text = classnames[object.classID] + ": " + cv::format("%.2f", object.score);
        int lensize = text.length();
        cv::rectangle(frame, cv::Rect(object.x, object.y, object.w - lensize*2, 20), cv::Scalar(0, 255, 0), -1, cv::LINE_AA);  // filled
    }
    return frame;
}

void YOLO::show2(cv::Mat frame ,std::vector<object2d> result,std::string save_path){
    int objectsize = result.size();
    if(objectsize <1){
        std::cout << "no object"<< std::endl;
    }
    for(int i=0;i<objectsize;i++){
        object2d object=result[i];
        std::cout << object.x << " "<<object.y << " " << object.w << " " << object.h << " " << classnames[object.classID] <<std::endl;
        cv::rectangle(frame, cv::Rect(object.x, object.y, object.w, object.h), cv::Scalar(0, 0, 255), 2);
        std::string text = classnames[object.classID] + ": " + cv::format("%.2f", object.score);
        auto font_face = cv::FONT_HERSHEY_DUPLEX;
        auto font_scale = 1.0;
        int thickness = 1;
        int baseline=0;
        auto s_size = cv::getTextSize(text, font_face, font_scale, thickness, &baseline);
        cv::rectangle(frame,
                      cv::Point(object.x, object.y - s_size.height - 5),
                      cv::Point(object.x + s_size.width, object.y),
                                  cv::Scalar(0, 0, 255), -1);
        cv::putText(frame, text, cv::Point(object.x, object.y - 5),
                                font_face , font_scale, cv::Scalar(255, 255, 255), thickness);
    }
    //cv::imshow("", frame);
    //cv::waitKey();
    cv::imwrite(save_path,frame);


}



void YOLO::print(std::vector<object2d> result){
    int objectsize = result.size();
    if(objectsize <1){
        std::cout << "no object"<< std::endl;
    }
    for(int i=0;i<objectsize;i++){
        object2d object=result[i];
        std::cout << object.x << " "<<object.y << " " << object.w << " " << object.h << " " << classnames[object.classID] <<" " <<object.score  <<std::endl;
    }

}

void YOLO::saverults(std::string name_path,std::vector<object2d> result)
{
    int objectsize = result.size();
    std::ofstream infer_res;
    infer_res.open(name_path, std::ios::out);
    for(int i=0;i<objectsize;i++){
        object2d object=result[i];
        infer_res  << object.x << " "<<object.y << " " << object.w << " " << object.h << " " << object.classID <<" " <<object.score  << std::endl;
    }
    infer_res.close();


}




std::vector<torch::Tensor> YOLO::non_max_suppression(torch::Tensor preds)
{
    //std::cout << preds[0][0]<< std::endl;
    std::vector<torch::Tensor> output;
    for (size_t i = 0; i < preds.sizes()[0]; ++i)
    {
        torch::Tensor pred = preds.select(0, i);

        //GPU������Ϊcuda�������ͣ�nms֮ǰҪת��cpu������ᱨ��
        pred = pred.to(at::kCPU); //���ӵ�������pred = pred.to(at::kCPU); ע��preds���������ͣ�ת��cpu���к���

        // Filter by scores
        torch::Tensor scores = pred.select(1, 4) * std::get<0>(torch::max(pred.slice(1, 5, pred.sizes()[1]), 1));
        pred = torch::index_select(pred, 0, torch::nonzero(scores > score_thresh).select(1, 0));
        if (pred.sizes()[0] == 0) continue;

        // (center_x, center_y, w, h) to (left, top, right, bottom)
        pred.select(1, 0) = pred.select(1, 0) - pred.select(1, 2) / 2;
        pred.select(1, 1) = pred.select(1, 1) - pred.select(1, 3) / 2;
        pred.select(1, 2) = pred.select(1, 0) + pred.select(1, 2);
        pred.select(1, 3) = pred.select(1, 1) + pred.select(1, 3);

        // Computing scores and classes
        std::tuple<torch::Tensor, torch::Tensor> max_tuple = torch::max(pred.slice(1, 5, pred.sizes()[1]), 1);
        pred.select(1, 4) = pred.select(1, 4) * std::get<0>(max_tuple);
        pred.select(1, 5) = std::get<1>(max_tuple);

        torch::Tensor  dets = pred.slice(1, 0, 6);

        torch::Tensor keep = torch::empty({ dets.sizes()[0] });
        torch::Tensor areas = (dets.select(1, 3) - dets.select(1, 1)) * (dets.select(1, 2) - dets.select(1, 0));
        std::tuple<torch::Tensor, torch::Tensor> indexes_tuple = torch::sort(dets.select(1, 4), 0, 1);
        torch::Tensor v = std::get<0>(indexes_tuple);
        torch::Tensor indexes = std::get<1>(indexes_tuple);
        int count = 0;
        while (indexes.sizes()[0] > 0)
        {
            keep[count] = (indexes[0].item().toInt());
            count += 1;

            // Computing overlaps
            torch::Tensor lefts = torch::empty(indexes.sizes()[0] - 1);
            torch::Tensor tops = torch::empty(indexes.sizes()[0] - 1);
            torch::Tensor rights = torch::empty(indexes.sizes()[0] - 1);
            torch::Tensor bottoms = torch::empty(indexes.sizes()[0] - 1);
            torch::Tensor widths = torch::empty(indexes.sizes()[0] - 1);
            torch::Tensor heights = torch::empty(indexes.sizes()[0] - 1);
            for (size_t i = 0; i < indexes.sizes()[0] - 1; ++i)
            {
                lefts[i] = std::max(dets[indexes[0]][0].item().toFloat(), dets[indexes[i + 1]][0].item().toFloat());
                tops[i] = std::max(dets[indexes[0]][1].item().toFloat(), dets[indexes[i + 1]][1].item().toFloat());
                rights[i] = std::min(dets[indexes[0]][2].item().toFloat(), dets[indexes[i + 1]][2].item().toFloat());
                bottoms[i] = std::min(dets[indexes[0]][3].item().toFloat(), dets[indexes[i + 1]][3].item().toFloat());
                widths[i] = std::max(float(0), rights[i].item().toFloat() - lefts[i].item().toFloat());
                heights[i] = std::max(float(0), bottoms[i].item().toFloat() - tops[i].item().toFloat());
            }
            torch::Tensor overlaps = widths * heights;

            // FIlter by IOUs
            torch::Tensor ious = overlaps / (areas.select(0, indexes[0].item().toInt()) + torch::index_select(areas, 0, indexes.slice(0, 1, indexes.sizes()[0])) - overlaps);
            indexes = torch::index_select(indexes, 0, torch::nonzero(ious <= iou_thresh).select(1, 0) + 1);
        }
        keep = keep.toType(torch::kInt64);
        output.push_back(torch::index_select(dets, 0, keep.slice(0, 0, count)));
    }
    return output;
}
