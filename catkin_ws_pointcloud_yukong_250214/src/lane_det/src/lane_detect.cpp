#include <lane_detect.h>

bool Comparey(std::vector<cv::Point2i> a, std::vector<cv::Point2i> b) {
    //从大到小排序
    return a[0].y > b[0].y;
}

LaneDet::LaneDet(ros::NodeHandle nh, const char *model_path) {


    std::string node_name = ros::this_node::getName(); //获取节点名称
    nh.param(  node_name+ "/lanedebug",lanedebug,lanedebug);
    nh.param(node_name+"/CarId",CarId,CarId);
    std::string CarIdName = std::to_string(CarId);
    nh.param(node_name+"/point_cloud/lidar2backR"+ CarIdName, lidar2backR, lidar2backR);
    nh.param(node_name+"/point_cloud/lidar2backT"+ CarIdName, lidar2backT, lidar2backT);


    sub_img = nh.subscribe("/wj_camera_1", 1, &LaneDet::imageCallback, this);
    // sub_cloud = nh.subscribe("/middle/rslidar_points", 1, &LaneDet::cloudCallback, this);
    sub_cloud = nh.subscribe("/vanjee_points739_front", 1, &LaneDet::cloudCallback, this);


    if(lanedebug){
        pub_cloud = nh.advertise<sensor_msgs::PointCloud2>("/lane_points", 1);
    }
    pub_cloudrviz = nh.advertise<sensor_msgs::PointCloud2>("/lane_pointsrviz", 1);
    pub_lines = nh.advertise<common_msgs::lanes>("/lane_3d", 1);
//    session_options.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
//    session_options.SetInterOpNumThreads(8);
//    OrtSessionOptionsAppendExecutionProvider_CUDA(session_options, 0);
//    session = Session(env, model_path, session_options);
//    AllocatorWithDefaultOptions allocator;
//    input_names.push_back(session.GetInputName(0, allocator));
//    output_names.push_back(session.GetOutputName(0, allocator));

    if (torch::cuda::is_available()){
        device_type = at::kCUDA;
        //std::cout << "cuda is ok" << std::endl;
    }




    module = torch::jit::load(model_path);  //best.torchscript3.pt//yolov5x.torchscript.pt
    module.to(device_type); //
    module.eval();





    pub_alltime = nh.advertise<common_msgs::elapsedtime>("/elapsedtime/lane", 1);
    ros::param::set("/version/lane", "1.1.0");
    image_transport::ImageTransport img_trn(nh);
    pub_img = img_trn.advertise("/cameralane", 1);
    m_publiserText = nh.advertise<jsk_rviz_plugins::OverlayText>("/elapsedtime", 1, true);

}

void LaneDet::imageCallback(const sensor_msgs::ImageConstPtr &input_img) {

    try {
        cv::Mat temp = cv_bridge::toCvShare(input_img, "bgr8")->image;
        frame = temp.clone();
        std::cout << "frame shape: " << frame.size() << std::endl;
        std::cout << "***********************" << std::endl;
    }
    catch (cv_bridge::Exception &e) {
        ROS_ERROR("Could not convert from '%s' to 'mono8'.", input_img->encoding.c_str());
    }
}

void LaneDet::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &input_cloud) {

    try {
        header = input_cloud->header;
        pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        fromROSMsg(*input_cloud, *pcl_cloud);
        inpoints = *pcl_cloud;
    }
    catch (pcl::PCLException &e) {
        ROS_ERROR("Could not convert from 'ros_cloudmsg' to 'pcl_cloud'.");
    }
}

void LaneDet::run() {
    at::set_num_threads(1); // 设置cpu为单核
    torch::set_num_interop_threads(1);
    ros::Rate rate(20);
    int k = 0;
    ros::spinOnce();
    if (inpoints.size() > 0) {
        ground_segment(inpoints);
    } else {
        ROS_ERROR("Please provide point cloud data");
        coefficient[0] = -0.00613918;
        coefficient[1] = -0.000178062;
        coefficient[2] = -0.999981;
        coefficient[3] = -1.95195;
    }
    // ROS_ERROR(" 1123 'pcl_cloud'.",a.empty());


    while (ros::ok()) {
        ros::spinOnce();
        if (!frame.empty()) {

            if (k > 10) {
                ground_segment(inpoints);
                k = 0;
            }
            long stamp = ros::Time::now().toSec() * 1000;
            pcl::PointCloud<pcl::PointXYZ> lane_3d;
            detect(frame, lane_3d);
            float time1 = ros::Time::now().toSec() * 1000 - stamp;


            if(lanedebug){
                std::cout << red << "ALL TIME: " << reset << time1 << "ms !" << std::endl;
            }

            ///////////////////////////////////
            common_msgs::elapsedtime alltime;
            alltime.time = time1;
            pub_alltime.publish(alltime);
            //////////////////////////////////////////
            //格式转换
            std_msgs::Header head;
            head.stamp = ros::Time::now();
            head.frame_id = "car";
            sensor_msgs::ImagePtr sensorImg = cv_bridge::CvImage(head, "bgr8", frame).toImageMsg();
            //发布点云
            pub_img.publish(sensorImg);
            sensor_msgs::PointCloud2 cloud_msg;
            toROSMsg(lane_3d, cloud_msg);
            cloud_msg.header.frame_id = "car";
            pub_cloud.publish(cloud_msg);
            frame.release();
            k++;
        }

        rate.sleep();
    }
}

cv::Mat LaneDet::resize_image(cv::Mat srcimg) {
    //    cv::Mat tmpimg, dstimg;
    //    cv::resize(srcimg, tmpimg, cv::Size(oriWidth, oriHeight));
    //    cv::Rect roi = cv::Rect(0, cutHeight, oriWidth, oriHeight - cutHeight);
    //    tmpimg = tmpimg(roi);
    //    cv::resize(tmpimg, dstimg, cv::Size(inpWidth, inpHeight));
    cv::Mat tmpimg, dstimg;
    cv::resize(srcimg, tmpimg, cv::Size(inpWidth, oriHeight));
    cv::Rect roi = cv::Rect(0, cutHeight, inpWidth, inpHeight);
    tmpimg = tmpimg(roi);
    return tmpimg;


}

void LaneDet::normalize_(cv::Mat img) {
    int row = img.rows;
    int col = img.cols;
    this->input_image_.resize(row * col * 3);
    for (int c = 0; c < 3; c++) {
        for (int i = 0; i < row; i++) {
            for (int j = 0; j < col; j++) {
                float pix = img.ptr<uchar>(i)[j * 3 + c];
                this->input_image_[c * row * col + i * col + j] = pix / 255.0;
            }
        }
    }
}

//void LaneDet::lane_nms(std::vector<std::vector<float>> &nms_predictions) {
//    sort(nms_predictions.begin(), nms_predictions.end(),
//         [](const std::vector<float> &a, const std::vector<float> &b) { return a[1] > b[1]; });
//    std::vector<bool> isSuppressed(nms_predictions.size(), false);
//    for (int i = 0; i < nms_predictions.size(); i++) {
//        if (isSuppressed[i]) { continue; }
//        for (int j = i + 1; j < nms_predictions.size(); j++) {
//            if (isSuppressed[j]) { continue; }
//            int start_a = int(nms_predictions[i][2] * this->num_strip + 0.5);
//            int start_b = int(nms_predictions[j][2] * this->num_strip + 0.5);
//            int start = std::max(start_a, start_b);
//            float end_a = start_a + nms_predictions[i][5] * this->num_strip - 1 + 0.5 -
//                          ((int) ((nms_predictions[i][5] * this->num_strip - 1) < 0));
//            float end_b = start_b + nms_predictions[j][5] * this->num_strip - 1 + 0.5 -
//                          ((int) ((nms_predictions[j][5] * this->num_strip - 1) < 0));
//            float end = std::min(std::min(end_a, end_b), float(this->num_strip));
//            if ((end - start) < 0) { continue; }
//            float dist = 0;
//            for (int k = 6 + start; k < 6 + int(end); k++) {
//                if (nms_predictions[i][k] < nms_predictions[j][k]) {
//                    dist += (this->inpWidth - 1) * (nms_predictions[j][k] - nms_predictions[i][k]);
//
//                } else {
//                    dist += (this->inpWidth - 1) * (nms_predictions[i][k] - nms_predictions[j][k]);
//                }
//            }
//
//            if (dist < (this->nmsThreshold * (end - start + 1))) {
//                isSuppressed[j] = true;
//            }
//        }
//    }
//    int idx_t = 0;
//    nms_predictions.erase(remove_if(nms_predictions.begin(), nms_predictions.end(), [&idx_t, &isSuppressed](
//            const std::vector<float> &f) { return isSuppressed[idx_t++]; }), nms_predictions.end());
//
//}

std::vector<std::vector<float>> LaneDet::lane_nms(std::vector<std::vector<float>> &nms_predictions) {
    std::sort(nms_predictions.begin(), nms_predictions.end(),
              [](const std::vector<float> &a, const std::vector<float> &b) { return a[1] > b[1]; });
    std::vector<bool> isSuppressed(nms_predictions.size(), false);
    const int num_strip = this->num_strip;
    const float inpWidthMinusOne = this->inpWidth - 1;
    const float nmsThreshold = this->nmsThreshold;
    std::vector<std::vector<float>> nms_predictionsnew;
    for (int i = 0; i < nms_predictions.size(); i++) {
        if (isSuppressed[i]) {
            continue;
        }
        int start_a = static_cast<int>(nms_predictions[i][2] * num_strip + 0.5);
        float end_a = start_a + nms_predictions[i][5] * num_strip - 1 + 0.5 -
                      static_cast<int>((nms_predictions[i][5] * num_strip - 1) < 0);
        //std::cout << "111##################################" << std::endl;
        for (int j = i + 1; j < nms_predictions.size(); j++) {
            if (isSuppressed[j]) {
                continue;
            }
            int start_b = static_cast<int>(nms_predictions[j][2] * num_strip + 0.5);
            float end_b = start_b + nms_predictions[j][5] * num_strip - 1 + 0.5 -
                          static_cast<int>((nms_predictions[j][5] * num_strip - 1) < 0);
            int start = std::max(start_a, start_b);
            float end = std::min(std::min(end_a, end_b), static_cast<float>(num_strip));

            if ((end - start) < 0) {
                continue;
            }
            //std::cout << "222################################## " << nmsThreshold * (end - start + 1) << std::endl;
            float dist = 0;

            for (int k = 6 + start; k < 6 + static_cast<int>(end); k++) {
                float diff = std::abs(nms_predictions[i][k] - nms_predictions[j][k]);
                dist += inpWidthMinusOne * diff;
            }
            //std::cout << "222##################################dist  " << dist << std::endl;
            if (dist < (nmsThreshold * (end - start + 1))) {
                isSuppressed[j] = true;
            }
        }
    }
    //    auto removeCondition = [&isSuppressed](const std::vector<float>& f) {
    //        static int idx_t = 0;
    //        return isSuppressed[idx_t++];
    //    };
    //for (int jjj = 0; jjj < isSuppressed.size(); jjj++) {
    //    std::cout << "isSuppressed[idx_t]  " << isSuppressed[jjj] << std::endl;
    //}
    for (int kk = 0; kk < isSuppressed.size(); kk++) {
        if (!isSuppressed[kk]) {
            nms_predictionsnew.push_back(nms_predictions[kk]);
        }
    }
    //nms_predictions.erase(std::remove_if(nms_predictions.begin(), nms_predictions.end(), removeCondition), nms_predictions.end());
    //std::cout << "lane_nms  " << nms_predictions.size() << std::endl;
    isSuppressed.clear();
    return nms_predictionsnew;
}


bool LaneDet::Lane_IOU(std::vector<float> &parent_box, std::vector<float> &compared_box, float threshold) {


    int n_offsets = 72;
    int n_strips = n_offsets - 1;

//    int start_a = static_cast<int>(parent_box[2] * n_strips + 0.5);  // add 0.5 trick to make int() like round
//    int start_b = static_cast<int>(compared_box[2] * n_strips + 0.5);
//    int start = std::max(start_a, start_b);
//    float end_a = start_a + parent_box[4] - 1 + 0.5 - static_cast<int>((parent_box[4] - 1) < 0);
//    float end_b = start_b + compared_box[4] - 1 + 0.5 - static_cast<int>((compared_box[4] - 1) < 0);
//    float end = std::min(std::min(end_a, end_b), 71.0f);


    int start_a = static_cast<int>(parent_box[2] * num_strip + 0.5);
    float end_a = start_a + parent_box[5] * num_strip - 1 + 0.5 - static_cast<int>((parent_box[5] * num_strip - 1) < 0);

    int start_b = static_cast<int>(compared_box[2] * num_strip + 0.5);
    float end_b =
            start_b + compared_box[5] * num_strip - 1 + 0.5 - static_cast<int>((compared_box[5] * num_strip - 1) < 0);
    int start = std::max(start_a, start_b);
    float end = std::min(std::min(end_a, end_b), static_cast<float>(num_strip));


    if (end - start < 0) {
        return false;
    }
    std::cout << "##################################" << std::endl;
    float dist = 0;
    for (int i = 6 + start; i < 6 + static_cast<int>(end); i++) {
        if (i > (6 + end)) {
            break;
        }
        if (parent_box[i] < compared_box[i]) {
            dist += compared_box[i] - parent_box[i];
        } else {
            dist += parent_box[i] - compared_box[i];
        }
    }
    std::cout << "dist:" << dist << "   " << threshold * (end - start + 1) << std::endl;
    return dist < (threshold * (end - start + 1));
}

void
LaneDet::lane_nmshc(std::vector<std::vector<float>> &proposals, std::vector<float> &scores, int overlap, int top_k) {
    std::vector<int> indices(scores.size());
    std::iota(indices.begin(), indices.end(), 0);
    std::sort(indices.begin(), indices.end(), [&scores](int a, int b) { return scores[a] > scores[b]; });

    std::vector<int> keep_index;
    std::vector<bool> r_filters(scores.size(), false);

    for (int i = 0; i < indices.size(); ++i) {
        if (r_filters[i]) {
            continue;
        }
        keep_index.push_back(indices[i]);
        if (keep_index.size() > top_k) {
            break;
        }
        if (i == (scores.size() - 1)) {
            break;
        }
        for (int j = i + 1; j < indices.size(); ++j) {
            bool r_filter = this->Lane_IOU(proposals[i], proposals[j], overlap);
            if (r_filter) {
                r_filters[j] = true;
            }
        }
    }

    //int num_to_keep = keep_index.size();
    auto removeCondition = [&r_filters](const std::vector<float> &f) {
        static int idx_t = 0;
        return r_filters[idx_t++];
    };
    proposals.erase(std::remove_if(proposals.begin(), proposals.end(), removeCondition), proposals.end());
    //    return std::make_pair(keep_index, num_to_keep);


    for (int i = 0; i < r_filters.size(); i++) {
        std::cout << "r_filters:" << r_filters[i] << std::endl;
    }
    std::cout << "proposals:" << proposals.size() << std::endl;
}


std::vector<std::vector<cv::Point2i>> LaneDet::predictions_to_pred(std::vector<std::vector<float>> &nms_predictions) {
    std::vector<std::vector<cv::Point2i>> pred;
    std::vector<double> prior_ys;
    double d = (double) ((1.0 - 0) / (num_offset - 1));
    for (int i = 0; i < num_offset; i++) { prior_ys.push_back(double(1 - i * d)); }
    for (int i = 0; i < nms_predictions.size(); i++) {
        int start = std::min(std::max(0, int(round(nms_predictions[i][2] * num_strip))), num_strip);
        int length = std::max(0, int(round(nms_predictions[i][5] * num_strip)));
        int end = std::min(start + length - 1, num_offset - 1);
        //std::cout <<"end: " << end  <<"  " << length << "  "<< std::endl;
        //确定起始点
        std::vector<bool> mask;
        for (int j = 6; j < 6 + start; j++) {
            mask.push_back(bool((nms_predictions[i][j] >= 0.) & (nms_predictions[i][j] <= 1.)));
        }
        reverse(mask.begin(), mask.end());
        for (int j = 1; j < mask.size(); j++) { mask[j] = !(mask[j] && mask[j - 1]); }
        if (mask.size() != 0) { mask[0] = !mask[0]; }
        reverse(mask.begin(), mask.end());

        //std::cout<< i << " "<< nms_predictions[i].size() << std::endl;
        nms_predictions[i].erase(nms_predictions[i].begin(), nms_predictions[i].begin() + 6);
        nms_predictions[i].erase(nms_predictions[i].begin() + end + 1, nms_predictions[i].end());
        std::vector<double> lane_ys;
        lane_ys = prior_ys;
        //std::cout<< i << " "<< lane_ys.size() <<" " << end  << std::endl;
        lane_ys.erase(lane_ys.begin() + end + 1, lane_ys.end());

        //std::cout<< i << " "<< lane_ys.size() << std::endl;

        for (int k = 0; k < start; k++) {
            if (mask[k] == true && (nms_predictions[i].size())) {
                nms_predictions[i].erase(nms_predictions[i].begin());
                lane_ys.erase(lane_ys.begin());
            }
        }
        reverse(nms_predictions[i].begin(), nms_predictions[i].end());
        reverse(lane_ys.begin(), lane_ys.end());
        std::vector<double> lane_x, lane_y;
        for (int t = 0; t < lane_ys.size(); t++) {
            double x = double(nms_predictions[i][t]);
            lane_x.push_back(x);
            double y = (lane_ys[t] * (oriHeight - cutHeight) + cutHeight) / oriHeight;
            lane_y.push_back(y);
        }
        //样条插值
        if (lane_x.size() < 3) {
            continue;
        }
        tk::spline s(lane_y, lane_x);
        std::vector<int> xs, ys;
        std::vector<float> imgpoints = {0, 70, 113, 153, 190, 224, 255, 283, 308, 330, 349, 365, 378, 389, 398,
                                        405.846630,
                                        412.6074, 418.234, 423.652, 428.745, 433, 437, 440.5, 444, 447, 449.5, 451.5,
                                        453, 454, 454.5};
        for (int t = 0; t < imgpoints.size(); t++) {
            double y = double((1079.0 - imgpoints[t]) / 1080);
            if (y < (lane_y[0] - 0.01) | y > (lane_y.back() + 0.01)) {
                continue;
            }
            double x = s(y);
            if (x < 0 | x > 1) {
                continue;
            }
            xs.push_back(int(x * 1920));
            ys.push_back(int(y * 1080));

        }


        std::vector<cv::Point2i> lane;
        for (int t = 0; t < xs.size(); t++) {
            lane.push_back(cv::Point2f(xs[t], ys[t]));
        }
        pred.push_back(lane);
    }
    return pred;
}


//std::vector<std::vector<cv::Point2i>> LaneDet::predictions_to_pred(std::vector<std::vector<float>>& nms_predictions) {
//    std::vector<std::vector<cv::Point2i>> pred;
//    std::vector<double> prior_ys(num_offset);
//    double d = (1.0 - 0) / (num_offset - 1);
//    for (int i = 0; i < num_offset; i++) {
//        prior_ys[i] = 1 - i * d;
//    }
//    std::vector<float> imgpoints = {0, 70, 113, 153, 190, 224, 255, 283, 308, 330, 349, 365, 378, 389, 398,
//                                    405.846630, 412.6074, 418.234, 423.652, 428.745, 433, 437, 440.5, 444,
//                                    447, 449.5, 451.5, 453, 454, 454.5};
//    for (int i = 0; i < nms_predictions.size(); i++) {
//        int start = std::min(std::max(0, static_cast<int>(std::round(nms_predictions[i][2] * num_strip))), num_strip);
//        int length = std::max(0, static_cast<int>(std::round(nms_predictions[i][5] * num_strip)));
//        int end = std::min(start + length - 1, num_offset - 1);
//
//        std::vector<bool> mask(start, true);
//        for (int j = 0; j < start; j++) {
//            mask[j] = (nms_predictions[i][j + 6] >= 0.0) && (nms_predictions[i][j + 6] <= 1.0);
//        }
//        for (int j = 1; j < mask.size(); j++) {
//            mask[j] = mask[j] && !mask[j - 1];
//        }
//        if (!mask.empty()) {
//            mask[0] = !mask[0];
//        }
//
//        nms_predictions[i].erase(nms_predictions[i].begin(), nms_predictions[i].begin() + 6);
//        nms_predictions[i].erase(nms_predictions[i].begin() + end + 1, nms_predictions[i].end());
//
//        std::vector<double> lane_ys(prior_ys.begin(), prior_ys.begin() + end + 1);
//
//        for (int k = 0; k < start; k++) {
//            if (mask[k] && !nms_predictions[i].empty()) {
//                nms_predictions[i].erase(nms_predictions[i].begin());
//                lane_ys.erase(lane_ys.begin());
//            }
//        }
//
//        std::reverse(nms_predictions[i].begin(), nms_predictions[i].end());
//        std::reverse(lane_ys.begin(), lane_ys.end());
//
//        std::vector<double> lane_x, lane_y;
//        for (int t = 0; t < lane_ys.size(); t++) {
//            double x = nms_predictions[i][t];
//            lane_x.push_back(x);
//            double y = (lane_ys[t] * (oriHeight - cutHeight) + cutHeight) / oriHeight;
//            lane_y.push_back(y);
//        }
//
//        if (lane_x.size() < 3) {
//            continue;
//        }
//
//        tk::spline s(lane_y, lane_x);
//
//        std::vector<cv::Point2i> lane;
//        for (int t = 0; t < imgpoints.size(); t++) {
//            double y = (1079.0 - imgpoints[t]) / 1080;
//            if (y < (lane_y[0] - 0.01) || y > (lane_y.back() + 0.01)) {
//                continue;
//            }
//            double x = s(y);
//            if (x < 0 || x > 1) {
//                continue;
//            }
//            lane.push_back(cv::Point2i(static_cast<int>(x * 1920), static_cast<int>(y * 1080)));
//        }
//        pred.push_back(lane);
//    }
//
//    return pred;
//}



void LaneDet::imshow_lanes(cv::Mat &frame, std::vector<std::vector<cv::Point2i>> &lanes) {
    std::vector<cv::Scalar> COLORS = {cv::Scalar(255, 0, 0), cv::Scalar(0, 255, 0), cv::Scalar(0, 0, 255),
                                      cv::Scalar(255, 255, 0)};
    sort(lanes.begin(), lanes.end(),
         [](const std::vector<cv::Point2i> &a, const std::vector<cv::Point2i> &b) { return a[0].x < b[0].x; });
    for (int i = 0; i < lanes.size(); i++) {
        for (int j = 1; j < lanes[i].size(); j++) {
            line(frame, lanes[i][j - 1], lanes[i][j], COLORS[i], 8);
        }
    }
}

void LaneDet::back_projection(std::vector<std::vector<cv::Point2i>> &lanes, pcl::PointCloud<pcl::PointXYZ> &lane_3d) {
    common_msgs::lanes lane_4;
    lane_4.isvalid = 1;
    Eigen::Matrix3f R_inv = rotation_matrix.inverse();
    int midx = 960;
    int midy = 1079;
    float rw = 0;
    float lw = 0;
    float roffset = 0;
    float loffset = 0;
    int indexlane[2] = {-1, -1};
    float Xm_ = (midx - intrinsic_params(0, 2)) / intrinsic_params(0, 0);
    float Ym_ = (midy - intrinsic_params(1, 2)) / intrinsic_params(1, 1);
    Eigen::Vector3f cam_coordinatem(Xm_, Ym_, 1);
    float Zm = (coefficient.segment(0, 3).transpose() * R_inv * translation_vector - coefficient(3)) /
               (coefficient.segment(0, 3).transpose() * R_inv * cam_coordinatem);
    cam_coordinatem = Zm * cam_coordinatem;
    Eigen::Vector3f world_coordinate = R_inv * (cam_coordinatem - translation_vector);
    //pcl::PointXYZ lane_3dpoint;
    float mid3dx = world_coordinate(0);
    float mid3dy = world_coordinate(1);
    //lane_3dpoint.z = world_coordinate(2);
    sort(lanes.begin(), lanes.end(), Comparey);// max -> min   l -> r
    for (int i = 0; i < lanes.size(); i++) {
        float Xc_ = (lanes[i][0].x - intrinsic_params(0, 2)) / intrinsic_params(0, 0);
        float Yc_ = (lanes[i][0].y - intrinsic_params(1, 2)) / intrinsic_params(1, 1);
        Eigen::Vector3f cam_coordinate(Xc_, Yc_, 1);
        float Zc = (coefficient.segment(0, 3).transpose() * R_inv * translation_vector - coefficient(3)) /
                   (coefficient.segment(0, 3).transpose() * R_inv * cam_coordinate);
        cam_coordinate = Zc * cam_coordinate;
        Eigen::Vector3f world_coordinate = R_inv * (cam_coordinate - translation_vector);
        common_msgs::point3d pt;
        pt.x = world_coordinate(0);
        pt.y = world_coordinate(1);
        pt.z = world_coordinate(2);
        float distance = std::sqrt((pt.x - mid3dx) * (pt.x - mid3dx) + (pt.y - mid3dy) * (pt.y - mid3dy));
        if (distance < 3.7) {
            if (pt.y - mid3dy < 0) {
                rw = distance;
                indexlane[1] = i;
            } else {
                lw = distance;
                indexlane[0] = i;
            }
        }
        if (indexlane[1] != -1 & indexlane[0] != -1) break;
    }
    //////////r /////////////////////////////
    int chemode = 0;
    if (indexlane[0] != -1) {
        chemode += 1;
    }
    if (indexlane[1] != -1) {
        chemode += 2;
    }

    for (int i = 0; i < 2; i++) {
        if (indexlane[i] != -1) {
            common_msgs::lane laneone;
            laneone.id = i+1;//r  2  //l  1
            switch (i) {
                case 0: laneone.confidence = lw;break;
                case 1: laneone.confidence = rw;break;
            }
            //std::cout << "indexlane[i]: " << indexlane[i] << std::endl;
            for (int j = 0; j < lanes[indexlane[i]].size(); j++) {
                float Xc_ = (lanes[indexlane[i]][j].x - intrinsic_params(0, 2)) / intrinsic_params(0, 0);
                float Yc_ = (lanes[indexlane[i]][j].y - intrinsic_params(1, 2)) / intrinsic_params(1, 1);
                Eigen::Vector3f cam_coordinate(Xc_, Yc_, 1);
                float Zc = (coefficient.segment(0, 3).transpose() * R_inv * translation_vector - coefficient(3)) /
                           (coefficient.segment(0, 3).transpose() * R_inv * cam_coordinate);
                cam_coordinate = Zc * cam_coordinate;
                Eigen::Vector3f world_coordinate = R_inv * (cam_coordinate - translation_vector);
                pcl::PointXYZ lane_3dpoint;
                common_msgs::point3d pt;
                //lane_3dpoint.x = world_coordinate(0);
                //lane_3dpoint.y = world_coordinate(1);
                //lane_3dpoint.z = world_coordinate(2);
                float tempx,tempy,tempz;
                tempx =   world_coordinate(0) * lidar2backR[0] + world_coordinate(1) * lidar2backR[1] + world_coordinate(2) * lidar2backR[2] +    lidar2backT[0];
                tempy =   world_coordinate(0) * lidar2backR[3] + world_coordinate(1) * lidar2backR[4] + world_coordinate(2) * lidar2backR[5] +    lidar2backT[1];
                tempz =   world_coordinate(0) * lidar2backR[6] + world_coordinate(1) * lidar2backR[7] + world_coordinate(2) * lidar2backR[8] +    lidar2backT[2];
                lane_3dpoint.x =  tempx;
                lane_3dpoint.y =  tempy;
                lane_3dpoint.z =  tempz;
                pt.x = tempx;
                pt.y = tempy;
                pt.z = tempz;
                //pt.x =  world_coordinate(0);
                //pt.y =  world_coordinate(1);
                //pt.z =  world_coordinate(2);
                laneone.points.push_back(pt);
                lane_3d.push_back(lane_3dpoint);
            }
            lane_4.obs.push_back(laneone);
        }
    }
    /////////////////////////////////////////////////////////////////////////////////////

    pcl::PointCloud<pcl::PointXYZ> rvizpoints;

    if (chemode == 3) {
        //common_msgs::lane laneone;
        //laneone.id = 0;
        //laneone.value = rw + lw;
        int minlaneszie = std::min(lane_4.obs[0].points.size(), lane_4.obs[1].points.size());
        if(lanedebug){
            std::cout << "minlaneszie: " << lane_4.obs[0].points.size() << " " << lane_4.obs[1].points.size() << "   "
            << lane_4.obs.size() << std::endl;
        }
        std::cout << "minlaneszie: " << lanedebug << std::endl;
        std::vector<double> lane_ys3d;
        std::vector<double> lane_xs3d;
        std::vector<double> lane_zs3d;
        for (int j = 0; j < minlaneszie; j++) {
            ///////////////////////////camre computecenter///////////////////////////////////////////////
            ////////////////////////////////////////////////////////////////////////////
            common_msgs::point3d pt;
            pt.x = (lane_4.obs[0].points[j].x + lane_4.obs[1].points[j].x) / 2;
            pt.y = (lane_4.obs[0].points[j].y + lane_4.obs[1].points[j].y) / 2;
            pt.z = (lane_4.obs[0].points[j].z + lane_4.obs[1].points[j].z) / 2;
            pcl::PointXYZ lane_3dpoint;
            lane_3dpoint.x = (lane_4.obs[0].points[j].x + lane_4.obs[1].points[j].x) / 2;
            lane_3dpoint.y = (lane_4.obs[0].points[j].y + lane_4.obs[1].points[j].y) / 2;
            lane_3dpoint.z = (lane_4.obs[0].points[j].z + lane_4.obs[1].points[j].z) / 2;
            lane_xs3d.push_back(lane_3dpoint.x);
            lane_ys3d.push_back(lane_3dpoint.y);
            lane_zs3d.push_back(lane_3dpoint.z);
        }
        if (lane_xs3d.size() >= 3) {
            common_msgs::lane laneone;
            laneone.id = 0;
            laneone.confidence = rw + lw;
            //tk::spline sx(lane_xs3d, lane_ys3d);
            //tk::spline sz(lane_xs3d, lane_zs3d);
            tk::spline sx(lane_ys3d, lane_xs3d);
            tk::spline sz(lane_ys3d, lane_zs3d);

            float maxdisance = std::max(lane_4.obs[0].points[lane_4.obs[0].points.size() - 1].y,
                                        lane_4.obs[1].points[lane_4.obs[1].points.size() - 1].y);
            for (float t = 0; t < maxdisance; t += 0.1) {
                double x = sx(t);
                double z = sz(t);
                pcl::PointXYZ lane_3dpoint;
                lane_3dpoint.x = x;
                lane_3dpoint.y = t;
                lane_3dpoint.z = z;
                lane_3d.push_back(lane_3dpoint);
                common_msgs::point3d pt;
                pt.x =   x ;
                pt.y =   t ;
                pt.z =   z ;
                laneone.points.push_back(pt);
            }
            lane_4.obs.push_back(laneone);
        }
    }
    float RoadWidth = rw + lw;


    if(lanedebug){
        jsk_rviz_plugins::OverlayText m_text;
        m_text.action = jsk_rviz_plugins::OverlayText::ADD;
        m_text.width = 200;
        m_text.height = 100;
        m_text.left = 10;
        m_text.top = 10;
        m_text.text_size = 12;
        m_text.line_width = 2;
        //m_text.font = "DejaVu Sans Mono";
        std_msgs::ColorRGBA fgColor;
        fgColor.r = 25 / 255.0;
        fgColor.g = 1;
        fgColor.b = 240.0 / 255.0;
        fgColor.a = 1;
        std_msgs::ColorRGBA bgColor;
        bgColor.r = 1;
        bgColor.g = 1;
        bgColor.b = 1;
        bgColor.a = 0.2;
        m_text.fg_color = fgColor;
        m_text.bg_color = bgColor;
        m_text.text = "centermode: " + std::to_string(chemode) + "\n RoadWidth: " + std::to_string(RoadWidth) + "\nrw: " +
                std::to_string(rw)
                + "\nlw: " + std::to_string(lw)
                + "\nlanesize: " + std::to_string(lane_3d.size())
                ;
        m_publiserText.publish(m_text);
        std::cout << m_text.text << std::endl;
        //////////////////////////////////////////////////////////////////////////////////////////
        std::cout << "lane:" << lane_4.obs.size() << " road width: " << rw + lw << " mode " << chemode << std::endl;
    }


    lane_4.timestamp = header.stamp.toSec() * 1000;
    lane_4.gpstime = header.stamp.toSec() * 1000;
    pub_lines.publish(lane_4);

    sensor_msgs::PointCloud2 cloud_msg2;
    toROSMsg(rvizpoints, cloud_msg2);
    cloud_msg2.header.frame_id = "car";
    pub_cloudrviz.publish(cloud_msg2);



}

void LaneDet::detect(cv::Mat &frame, pcl::PointCloud<pcl::PointXYZ> &lane_3d) {
    ////////////////////////////////////////////////
    //resize(frame,frame,cv::Size(oriWidth,oriHeight));
    //cv::Mat UndistortImage;
    //cv::undistort(frame, UndistortImage, K, D, K);
    /////////////////////////////////////////////////
    cv::Mat dstimg = resize_image(frame);
    cv::cvtColor(dstimg, dstimg, cv::COLOR_BGR2RGB);  // BGR -> RGB
    dstimg.convertTo(dstimg, CV_32FC3, 1.0f / 255.0f);  // normalization 1/255
    auto tensor_img = torch::from_blob(dstimg.data, {1, dstimg.rows, dstimg.cols, dstimg.channels()}).to(
            device_type);
    tensor_img = tensor_img.permute({0, 3, 1, 2}).contiguous();  // BHWC -> BCHW (Batch, Channel, Height, Width)


    //normalize_(dstimg);
    //auto tensor_img = torch::from_blob(input_image_.data(), {1, dstimg.channels(),dstimg.rows, dstimg.cols}).to(
    //        device_type);

    std::vector<torch::jit::IValue> inputs;
    inputs.emplace_back(tensor_img);


    long stamp = ros::Time::now().toSec() * 1000;
    torch::jit::IValue output = module.forward(inputs);


    float time1 = ros::Time::now().toSec() * 1000 - stamp;


    std::cout << red << "INFENRCE TIME: " << reset << time1 << "ms !" << std::endl;




    auto preds = output.toTensor().select(0, 0);
    //在192条车道线中挑选预测概率大于设定的置信度阈值的结果
    std::vector<std::vector<float>> nms_predictions;
    std::vector<float> scores;
    for (int i = 0; i < num_proposal; i++) {
        torch::Tensor pred = preds.select(0, i);
        pred = pred.to(at::kCPU);
        //std::cout <<  pred.select(0, 0) << std::endl;
        float max_score = std::max(pred[0].item().toFloat(), pred[1].item().toFloat());
        float exp_p0 = std::exp(pred[0].item().toFloat() - max_score);
        float exp_p1 = std::exp(pred[1].item().toFloat() - max_score);
        float lane_score = exp_p1 / (exp_p0 + exp_p1);
        //std::cout << "123456   " <<  lane_score << std::endl;
        if (lane_score > confThreshold) {
            //std::cout <<  num_params << " " << pred.numel() << std::endl;
            std::vector<float> nms_prediction(pred.data_ptr<float>(), pred.data_ptr<float>() + pred.numel());
            nms_predictions.push_back(nms_prediction);
            scores.push_back(lane_score);
        }
        //pdata += num_params;
    }
    //std::cout << nms_predictions.size() << std::endl;
    int warning_signal = 0;
    //std::cout << "11  " << nms_predictions.size() << std::endl;
    //nms
    //lane_nmshc(nms_predictions,scores,nmsThreshold,max_lanes);
    std::vector<std::vector<float>> nms_predictionsnew = lane_nms(nms_predictions);
    //std::cout << "22  " << nms_predictionsnew.size() << std::endl;

    if (nms_predictionsnew.size() == 0) { warning_signal = 1; }

    if (warning_signal == 1) {
        std::string label = "无检测结果！";
        //putText(frame, label, cv::Point(750, 100), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 1);
    } else {
        //转换到图像平面的车道线坐标
        std::vector<std::vector<cv::Point2i>> lanes = predictions_to_pred(nms_predictionsnew);
        //反投影，生成世界坐标
        back_projection(lanes, lane_3d);
        //可视化
        this->imshow_lanes(frame, lanes);
    }



}

void LaneDet::ground_segment(pcl::PointCloud<pcl::PointXYZ> &inpoints) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr ground_points(new pcl::PointCloud<pcl::PointXYZ>);

    Eigen::VectorXf coefficienteigen;
    for (size_t i = 0; i < inpoints.size(); i++) {
        pcl::PointXYZ point = inpoints[i];
        if (point.z < -1.8 & point.x > 0 & abs(point.y) < 6) {
            ground_points->points.push_back(point);
        }
    }
    pcl::SampleConsensusModelPlane<pcl::PointXYZ>::Ptr model_plane(
            new pcl::SampleConsensusModelPlane<pcl::PointXYZ>(ground_points));
    pcl::RandomSampleConsensus<pcl::PointXYZ> ransac(model_plane);
    ransac.setDistanceThreshold(0.01);
    ransac.computeModel();
    ransac.getModelCoefficients(coefficienteigen);
    std::cout << "平面方程为：\n"
              << coefficienteigen[0] << "x + "
              << coefficienteigen[1] << "y + "
              << coefficienteigen[2] << "z + "
              << coefficienteigen[3] << " = 0"
              << coefficienteigen.size() << " 123456"
              << std::endl;

    coefficient[0] = coefficienteigen[0];
    coefficient[1] = coefficienteigen[1];
    coefficient[2] = coefficienteigen[2];
    coefficient[3] = coefficienteigen[3];

}

