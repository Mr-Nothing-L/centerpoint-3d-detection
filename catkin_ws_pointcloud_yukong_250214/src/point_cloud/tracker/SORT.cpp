//
// Created by root on 4/12/21.
//
#include <iostream>
#include <cmath>
#include "SORT.h"
#include "km.h"
#include <xtensor-blas/xlinalg.hpp>
#include <xtensor/xarray.hpp>
#include <xtensor/xrandom.hpp>
#include <xtensor/xadapt.hpp>
#include <xtensor/xnpy.hpp>
#include <utility>
#include <xtensor/xmath.hpp>
#include <xtensor/xcontainer.hpp>
#include <vector>



#include <iostream>
#include <string>
#include <xtensor/xarray.hpp>
#include <xtensor/xnpy.hpp>
#include <typeinfo>
int KalmanBoxTracker::_count = 0;

KalmanBoxTracker::KalmanBoxTracker(xt::xarray<float> bbox) {

    _use_acc_model = 0;
    _track_angle = None;
    _final_angle = None;
//    std::cout<<bbox<<std::endl;
    if (bbox(7) == 0 or bbox(7) == 2 or bbox(7) == 6){
        _use_acc_model = 1;
        _kf = KalmanFilter(8, 4);
        _kf._F = xt::xarray<float>({
                {1, 0, 0, 0, 0.1, 0, 0.005, 0},
                {0, 1, 0, 0, 0, 0.1, 0, 0.005},
                {0, 0, 1, 0, 0, 0, 0, 0},
                {0, 0, 0, 1, 0, 0, 0, 0},
                {0, 0, 0, 0, 1, 0, 0.1, 0},
                {0, 0, 0,  0, 0, 1, 0, 0.1},
                {0, 0,  0, 0, 0, 0, 1, 0},
                {0, 0, 0, 0, 0, 0, 0, 1}});
        _kf._H = xt::xarray<float>({
               {1, 0, 0, 0, 0, 0, 0, 0},
               {0, 1, 0, 0, 0, 0, 0, 0},
               {0, 0, 1, 0, 0, 0, 0, 0},
               {0, 0, 0, 1, 0, 0, 0, 0}});
        _kf._Q *= 0.1; // init value
        _kf._R *= 1;
        _kf._P *= 10;
        xt::view(_kf._P, xt::range(4, 6), xt::range(4, 6)) *= 1000;
    }
    else{
        _use_acc_model = 0;
        _kf = KalmanFilter(7, 4);
        _kf._F = xt::xarray<float>({
               {1, 0, 0, 0, 1, 0, 0},
               {0, 1, 0, 0, 0, 1, 0},
               {0, 0, 1, 0, 0, 0, 1},
               {0, 0, 0, 1, 0, 0, 0},
               {0, 0, 0, 0, 1, 0, 0},
               {0, 0, 0, 0, 0, 1, 0},
               {0, 0, 0, 0, 0, 0, 1}});
        _kf._H = xt::xarray<float>({
               {1, 0, 0, 0, 0, 0, 0},
               {0, 1, 0, 0, 0, 0, 0},
               {0, 0, 1, 0, 0, 0, 0},
               {0, 0, 0, 1, 0, 0, 0}});
        _kf._Q(_kf._Q.shape(0) - 1, _kf._Q.shape(1) - 1) *= 0.01; // init value
        xt::view(_kf._Q, xt::range(4, _kf._Q.shape(0)), xt::range(4, _kf._Q.shape(1))) *= 0.01;
        _kf._R *= 10;
        _kf._P *= 10;
        xt::view(_kf._P, xt::range(4, 6), xt::range(4, 6)) *= 1000;
    }
    xt::xarray<float> bbox_ = xt::view(bbox, xt::range(0, 4));
//    std::cout<<bbox_.reshape({-1, 1})<<"\n";
    xt::view(_kf._x, xt::range(0, 4)) = bbox_.reshape({bbox_.size(), 1});
    _bbox = bbox;
    _time_since_update = 0;
    _min_q = true;
    _max_q = false;

    _final_angle = None;
    _id = _count;  //
    _count += 1;
    _count = _count % 10000;
//    _history = xt::zeros<float>({1,4});
    _label_dict ={{0, xt::xarray<float>({1.95017717, 4.60718145, 1.72270761})},
                  {1, xt::xarray<float>({0.60058911, 1.68452161, 1.27192197})},
                  {2, xt::xarray<float>({2.94046906, 11.1885991, 3.47030982})},
                  {3, xt::xarray<float>({0.76279481, 2.09973778, 1.44403034})},
                  {4, xt::xarray<float>({0.66344886, 0.7256437, 1.75748069})},
                  {5, xt::xarray<float>({0.39694519, 0.40359262, 1.06232151})},
                  {6, xt::xarray<float>({2.4560939, 6.73778078, 2.73004906})}};
    _high_speed = false;
    _low_speed = false;

    _dynamic = false;
    _static = false;
    _hits = 0;
    _speed = 0;
    _speed_thresh = 3;
    detindex = bbox(9);
}

void KalmanBoxTracker::update(xt::xarray<float> bbox) {
//    std::cout<<bbox<<"\n";
    _time_since_update = 0;
    std::vector<xt::xarray<float>>::iterator it;

    // clear _history
    for (it = _history.begin(); it != _history.end();)
    {
        it = _history.erase(it);
    }
    _hits += 1;
    xt::xarray<float> bbox_ = xt::view(bbox, xt::range(0, 4));
    bbox_ = bbox_.reshape({int (bbox_.size() / 4), 4});
    _kf.update(bbox_);
    _bbox = bbox;
    //std::cout<<_bbox<<"\n";
    //if (_bbox(7) == 5)
    //    _bbox[7] = 4;
    //['car', 'bicycle', 'bus', 'tricycle', 'pedestrian', 'semitrailer', 'truck', 'jtruck']
    //Add category storage matrix
    _label_box.push_back(int (_bbox(7)));
    if (_label_box.size() > 50){
        for (int i = 0; i < _label_box.size() - 50; ++i) {
            _label_box.erase(_label_box.begin()); // delete first N
        }
    }
    if (_label_box.size() > 0){
        int more_label = 0;
        //int max_times_ele_index = 0;
        int temp_max_count = 0;
        for (size_t i = 0; i < _label_box.size(); ++i)
        {
            int m_count = std::count(_label_box.begin(), _label_box.end(), _label_box[i]);
            if (m_count > temp_max_count)
            {
                temp_max_count = m_count;
                more_label = _label_box[i];
            }
        }
//        std::cout<<<<"\n";

        _label = more_label;
        // Use the category with the most occurrences as the current category
        // However, it is not advisable to modify the category of the matrix
        // It will lead to one judgment and cannot be modified later
        //if ((float (temp_max_count) / float (_label_box.size())) > 0.7){
        //    _bbox(7) = _label;
        //    _label_box[_label_box.size() - 1] = more_label;
        //}
    } else{
        _label = _bbox(7);
    }

//    std::cout<<_kf._x<<"\n";
//    std::cout<<_kf._x(4)<<"\n";
//    std::cout<<_kf._x(0, 4)<<"\n";
//    std::cout<<_kf._x(4, 0)<<"\n";
    if (_use_acc_model)

        _speed = std::sqrt(std::pow(_kf._x(4, 0), 2) + std::pow(_kf._x(5, 0), 2));
    else
        _speed = 10 * std::sqrt(std::pow(_kf._x(4, 0), 2) + std::pow(_kf._x(5, 0), 2));

    if (_speed > _speed_thresh){
        _high_speed = true;
        _low_speed = false;
    } else{
        _high_speed = false;
        _low_speed = true;
    }

    if (_state_judge.size() > 9){
        float diff_x = _state_judge[_state_judge.size() - 1](0) - _state_judge[0](0);
        float diff_y = _state_judge[_state_judge.size() - 1](1) - _state_judge[0](1);
        float diff_dis = std::sqrt(diff_x * diff_x + diff_y * diff_y);
        _static = _speed < 3 && diff_dis < 1.5;
        _dynamic = !(_speed < 3 && diff_dis < 1.5);
    }

    if (_label == 0 or _label == 2 or _label == 6){
        if (!_high_speed and _min_q){
            _kf._Q *= 0.1;
            _min_q = false;
            _max_q = true;
        }
        if (_high_speed and _max_q){
            _kf._Q *= 10;
            _min_q = true;
            _max_q = false;
        }
    }
//    for (auto iiii : _state) {
//        std::cout<<iiii<<"\n";
//    }
    if (_speed > 0.8) {
        xt::xarray<float> x_ = xt::view(_kf._x, xt::range(0, 2));
        _state.push_back(x_.reshape({1, x_.size()}));
    }
//    std::cout<<_state.size()<<"\n";
    int l_state = _state.size();
    if (_high_speed){
        if (l_state > 10){
            for (int i = 0; i < l_state - 10; ++i){
                _state.erase(_state.begin() + 0); // delete first N
            }
        }
    } else{
        if (l_state > 30){
            for (int i = 0; i < l_state - 30; ++i){

                _state.erase(_state.begin() + 0); // delete first N

            }
        }
    }

    _angle_box.push_back(_bbox);
    int l_box = _angle_box.size();
    if (l_box > 10){
        for (int i = 0; i < l_box - 10; ++i)
            _angle_box.erase(_angle_box.begin()); // delete first N
    }

    detindex = bbox(9);
}


std::pair<xt::xarray<float>, xt::xarray<float>> KalmanBoxTracker::predict() {
    if (_speed > 2 or _time_since_update < 3){
        _kf.predict();
    }

    _time_since_update += 1;
    //########30##直接使用box_lidar#####不需要进行转换##########
    xt::xarray<float> output_history = xt::view(_kf._x, xt::range(0, 4));
    output_history.reshape({1, 4});
    _history.push_back(output_history);

    _state_judge.push_back(_kf._x);
    // #####*****  这里存储的是判断动静的状态量，在预测中给出，保证状态的连续性  *****#####
    int l_state_judge = _state_judge.size();
    if (l_state_judge > 10){
        for (int i = 0; i < l_state_judge - 10; ++i)
            _state_judge.erase(_state_judge.begin()); // delete the first N
    }
    std::pair<xt::xarray<float>, xt::xarray<float>> p1{_history[_history.size() - 1], _bbox};
    return p1;
}

state_output KalmanBoxTracker::get_state() {

    xt::xarray<float> output_x = xt::view(_kf._x, xt::range(0, 4));
//    std::cout<<output_x<<"\n";
//    for (int i = 0; i < _angle_box.size(); ++i) {
//        std::cout<<_angle_box[i]<<"\n";
//    }

    if (_speed < 0.5 and _angle_box.size() > 1){
//        std::cout<<_angle_box[0]<<"\n";
        xt::xarray<float> x_mean = xt::zeros<float>({1, int (_angle_box[0].size())});
//        std::cout<<x_mean<<"\n";
        for (int i = 0; i < _angle_box.size(); ++i) {
            x_mean = xt::concatenate(xt::xtuple(x_mean, _angle_box[i].reshape({1, _angle_box[i].size()})), 0);
        }
//        std::cout<<x_mean<<"\n";
        output_x = xt::mean(xt::view(x_mean, xt::range(1, _angle_box.size() + 1), xt::range(0, 4)), 0);
//        std::cout<<output_x<<"\n";
        output_x.reshape({1, 4});
    }
    state_output res;
    res.x = output_x;
    res.bbox = _bbox;
    res.speed = _speed;
    res.angle_box = _angle_box;
    return res;
}

std::pair<xt::xarray<float>, xt::xarray<float>> sort::iou_jit_new(xt::xarray<float> &boxes,
                                                                  xt::xarray<float> &query_boxes, float eps) {
    int N = boxes.shape(0);
    int K = query_boxes.shape(0);
    xt::xarray<float> overlaps = xt::zeros<float>({N, K});
    xt::xarray<float> overlaps_new = xt::zeros<float>({N, K});
    for (int k = 0; k < K; ++k) {
        float box_area = (query_boxes(k, 2) - query_boxes(k, 0) + eps) * (query_boxes(k, 3) - query_boxes(k, 1) + eps);
        for (int n = 0; n < N; ++n) {
            float iw = std::min(boxes(n, 2), query_boxes(k, 2)) - std::max(boxes(n, 0), query_boxes(k, 0)) + eps;
            if (iw > 0){
                float ih = std::min(boxes(n, 3), query_boxes(k, 3)) - std::max(boxes(n, 1), query_boxes(k, 1)) + eps;
                if (ih > 0){
                    float ua = (boxes(n, 2) - boxes(n, 0) + eps) * (boxes(n, 3) - boxes(n, 1) + eps) + box_area - iw * ih;
                    overlaps(n, k) = iw * ih / ua;
                    overlaps_new(n, k) = iw * ih / box_area;
                }
            }
        }
    }
//    std::pair<xt::xarray<float>, xt::xarray<float>> res{overlaps, overlaps_new};
    return {overlaps, overlaps_new};
}




sort::match_out sort::associate_detections_to_trackers(xt::xarray<float> &detections, xt::xarray<float> &trackers) {
    sort::match_out associate_out;
    if (!trackers.size()){
        associate_out.matches = xt::empty<int>({0, 2});
        associate_out.unmatched_detections = xt::arange<int>(0,detections.shape(0));
        associate_out.unmatched_trackers = xt::empty<int>({0, 5});
        associate_out.cost_matrix = xt::xarray<float>({0});
        for (int i = 0; i < detections.shape(0); ++i) {
            associate_out.unmatched_detections_vector.push_back(i);
        }
        return associate_out;
    }



    auto iou_res = sort::rotate_nms_cc(detections, trackers);
//    std::cout<<iou_res<<"\n";
    xt::xarray<float> iou_matrix = iou_res.first;
    xt::xarray<float> iou_matrix_new = iou_res.second;
//    std::cout<<iou_matrix_new.shape(0)<<"\n";
//    std::cout<<iou_matrix_new.shape(1)<<"\n";
//    std::cout<<xt::view(iou_matrix, 1)<<"\n";
//    std::cout<<iou_matrix_new<<"\n";
    float iou_threshold = 0.000001;
    xt::xarray<float> cost_matrix = iou_matrix;
    /** ================== KM alg ======================*/
    // TODO: change it to Hungarian alg! 2021.04.14
    km::KuhnMunkres km_alg;
    km_alg.set_matrix(cost_matrix);
    km_alg.km();
    xt::xarray<int> matched_indices = km_alg.get_connect_result();
//    std::cout<<matched_indices<<"\n";
//    std::cout<<matched_indices<<"\n";
    std::vector<int> match_0, match_1;
    for (int i = 0; i < matched_indices.shape(0); ++i) {
        match_0.push_back(matched_indices(i, 0));
        match_1.push_back(matched_indices(i, 1));
    }

    std::vector<int> unmatched_detections;
    for (int j = 0; j < detections.shape(0); ++j) {
        if (std::find(match_0.begin(), match_0.end(), j) == match_0.end())
            unmatched_detections.push_back(j);
    }
    std::vector<int> unmatched_trackers;
    for (int k = 0; k < trackers.shape(0); ++k) {
        if (std::find(match_1.begin(), match_1.end(), k) == match_1.end())
            unmatched_trackers.push_back(k);
    }

//    std::cout<<trackers<<"\n";


    std::vector<int> matches_0, matches_1;
    for (int m = 0; m < matched_indices.shape(0); ++m) {
        int a = matched_indices(m, 0), b = matched_indices(m, 1);
//        std::cout<<iou_matrix(4, 0)<<"\n";
//        std::cout<< iou_matrix_new(a, b) << "\n";
//        std::cout<<iou_matrix(a, b)<<"\n";
//        std::cout<<iou_matrix_new(a, b)<<"\n";
//        std::cout<<trackers(b, trackers.shape(1) - 1)<<"\n";
        if ((iou_matrix(a, b) < iou_threshold) || (iou_matrix_new(a, b) < 0.148 && trackers(b, trackers.shape(1) - 1) < 3)){
            unmatched_detections.push_back(a);
            unmatched_trackers.push_back(b);
        } else{
            matches_0.push_back(matched_indices(m, 0));
            matches_1.push_back(matched_indices(m, 1));
        }
    }
    if (!matches_0.size())
        associate_out.matches = xt::empty<int>({0, 2});
    else{
        assert(matches_0.size() == matches_1.size());
        std::vector<std::size_t> shape = {matches_0.size(), 1};
        xt::xarray<int> xt_match0 = xt::adapt(matches_0, shape);
        xt::xarray<int> xt_match1 = xt::adapt(matches_1, shape);
        associate_out.matches = xt::concatenate(xt::xtuple(xt_match0, xt_match1), 1);
    }
    associate_out.unmatched_detections_vector = unmatched_detections;
    associate_out.unmatched_trackers_vector = unmatched_trackers;
    std::vector<std::size_t> shape_d = {unmatched_detections.size()};
    std::vector<std::size_t> shape_t = {unmatched_trackers.size()};
    associate_out.unmatched_detections = xt::adapt(unmatched_detections, shape_d);
    associate_out.unmatched_trackers = xt::adapt(unmatched_trackers, shape_t);
    associate_out.cost_matrix = iou_matrix;
    return associate_out;
}

Sort::Sort(int max_age, int min_hits):
            _max_age(max_age),
            _min_hits(min_hits){
    _max_age_new = 10;
    _frame_count = 0;
    _dis_thresh = 3;
    _angle_judge = 20;
}

Sort::Sort() {}

xt::xarray<float> Sort::update(xt::xarray<float> &dets) {

    //std::cout<<dets<<std::endl;
    //std::cout<<"stage1 : sucess!\n";
    _frame_count += 1;
    _frame_count = _frame_count % 20000;

    int l = _trackers.size();
    //std::cout << "stage1.1 : _trackers size " << _trackers.size() << std::endl;
    xt::xarray<float> trks = xt::zeros<float>({l, 7});
    //std::vector<int> to_del;
    xt::xarray<float> ret = xt::empty<float>({0, 16});
    for (int i = 0; i < l; ++i) {
        auto trk_pre = _trackers[i].predict();
        xt::xarray<float> pos = trk_pre.first;
        xt::xarray<float> bbox = trk_pre.second;
        //std::cout<< i<<" pos: "<< pos<<"\n";
        //std::cout<<i <<" bbox: "<< bbox<<"\n";
        pos = xt::view(pos, 0);
        xt::view(trks, i) = xt::xarray<float>({pos(0), pos(1), bbox(2), bbox(3), bbox(4),
                                               float (_trackers[i]._time_since_update),
                                               float (_trackers[i]._speed)});
        //if (xt::any(xt::isnan(pos))){
        //    to_del.push_back(i);
            //std::cout <<" //////////////////   "   << i <<" to_del: //////////////////////////"<<"\n";
        //}
    }
    //std::cout<<"stage2.1 : trks " << xt::adapt(trks.shape()) << " _trackers:  "<< _trackers.size() <<" 12345667  " << trks.size() << std::endl;
    std::vector<int> invalid;
    for (int j = 0; j < l; ++j) {     //这是按照行进行删除的，当超过范围会删除最后一行
        if (xt::any(xt::isinf(xt::view(trks, j))) || xt::any(xt::isnan(xt::view(trks, j))))
        {
            invalid.push_back(j);
            //std::cout <<" //////////////////   "   << j <<" invalid: //////////////////////////"<<"\n";
        }
    }
    trks = xt::view(trks, xt::drop(invalid));
    //std::cout<<"stage2 : sucess!\n";
    std::reverse(invalid.begin(), invalid.end());
    for (int i = 0; i < invalid.size(); ++i) {
        _trackers.erase(_trackers.begin() + invalid[i]);
    }
    //std::cout<<"stage2 : trks " << xt::adapt(trks.shape()) << " _trackers:  "<< _trackers.size() << std::endl;
    //std::cout<<"stage2 2.1: sucess!\n";
    auto match_res = sort::associate_detections_to_trackers(dets, trks);
    //std::cout<<"stage2 2.2: sucess!\n";
    auto matched = match_res.matches;
    auto unmatched_dets = match_res.unmatched_detections_vector;
    auto unmatched_trks = match_res.unmatched_trackers_vector;
    auto cost_matrix = match_res.cost_matrix;
    //std::cout<<"stage2 2.3: sucess!  " << _trackers.size() <<std::endl;
    //for( int j = 0; j < unmatched_trks.size(); ++j ){
    //    std::cout<<"stage2 2.3.1 unmatched_trks :  "<<   unmatched_trks[j] << std::endl;
    //}
    for (int i = 0; i < _trackers.size(); ++i) {
        //if (i == 67)
        //    printf("error");
        //std::cout<<"stage2 2.3.1:  "<< i << std::endl;
        if (std::find(unmatched_trks.begin(), unmatched_trks.end(), i) == unmatched_trks.end()){  //索引在未匹配上的数组中不存在，执行更新
            //std::cout<<"stage2 2.3.1.1:  "<< std::endl;
            //xt::dump_npy("/data/1.npy", matched);
            auto index = xt::where(xt::col(matched, 1) > i-1 &&  xt::col(matched, 1) < i+1)[0];
            //std::cout << "The type of d is " << typeid(indexs).name() << std::endl;
            //std::cout <<": "  <<  std::endl;
            //xt::dump_npy("/data/2.npy", indexs);
            //std::cout<<"stage2 2.3.1:  " << index[0] << std::endl;
            _trackers[i].update(xt::view(dets, matched(index[0], 0)));
            //std::cout<<"stage2 2.3.1: sucess! "<< std::endl;
        }
    }
    //std::cout<<"stage2 2.4: sucess!\n";

    for (int i = 0; i < unmatched_dets.size(); ++i) {
        xt::xarray<float> bbox_for_kalma = xt::view(dets, unmatched_dets[i], xt::all());
        _trackers.push_back(KalmanBoxTracker(bbox_for_kalma));
    }
    //std::cout<<"stage4 : sucess!\n";
    int num_tra = _trackers.size();
//    std::reverse(_trackers.begin(), _trackers.end());


    std::vector<int> to_del2;
    for (int i = _trackers.size() - 1; i >= 0 ; --i) {

        state_output res = _trackers[i].get_state();

        auto d = res.x;
        auto x_temp = res.bbox;
        auto trk_speed = res.speed;
        auto angle_box = res.angle_box;

        //std::cout<<d<<"\n";
        //std::cout<<x_temp<<"\n";


        d = d.reshape({d.size()});
        d.reshape({d.shape(0)});
        assert(xt::adapt(x_temp.shape()).size() == 1);
        auto angel_fmod = std::fmod(x_temp(4), 360.0);
        angel_fmod = angel_fmod >= 0 ? angel_fmod : 360.0 + angel_fmod;
        _trackers[i]._angle_list.push_back(angel_fmod);
        //std::cout<<"angel_fmod " << angel_fmod<<"\n";
        int l_tracker = _trackers[i]._angle_list.size();

        if (l_tracker > 10){
            for (int j = 0; j < l_tracker - 10; ++j) {
                _trackers[i]._angle_list.erase(_trackers[i]._angle_list.begin());
            }
        }


        if (_trackers[i]._angle_list.size() > 1){
            auto angle_diff = std::abs(_trackers[i]._angle_list[_trackers[i]._angle_list.size() - 1] -
                                           _trackers[i]._angle_list[_trackers[i]._angle_list.size() - 2]);
            if (angle_diff < _angle_judge || angle_diff > (360 - _angle_judge)){

            }
            else if(angle_diff > (180 - _angle_judge) && angle_diff < (180 + _angle_judge)){
                auto angel_inf = std::fmod((_trackers[i]._angle_list[_trackers[i]._angle_list.size() - 1] + 180) , 360);
                angel_inf = angel_inf >= 0 ? angel_inf : 360.0 + angel_inf;
                _trackers[i]._angle_list[_trackers[i]._angle_list.size() - 1] = angel_inf;
            }else
                _trackers[i]._angle_list[_trackers[i]._angle_list.size() - 1] = _trackers[i]._angle_list[_trackers[i]._angle_list.size() - 2];
        }
        _trackers[i]._detec_angle = _trackers[i]._angle_list[_trackers[i]._angle_list.size() - 1];

        if (_trackers[i]._state.size() > 1){
            _trackers[i]._track_angle = sort::cal_angle(_trackers[i]._state, _dis_thresh);
        }
        float head_angle;
        if (_trackers[i]._high_speed){
            if (std::abs(_trackers[i]._track_angle - None) > 0.2){
                head_angle = _trackers[i]._track_angle;
                _trackers[i]._final_angle = head_angle;
            }
            else{
                head_angle = _trackers[i]._detec_angle;
            }
        }
        else {
           if(std::abs(_trackers[i]._track_angle - None) > 0.2) {
                head_angle = _trackers[i]._track_angle;
                _trackers[i]._final_angle = head_angle;
            }
            else {
                head_angle = _trackers[i]._detec_angle;
            }
        }

        if (std::abs(_trackers[i]._final_angle - None) > 0.2){
            float angle_diff = std::fmod(std::abs(_trackers[i]._final_angle - head_angle), 360.0);
            angle_diff = angle_diff >= 0 ? angle_diff : 360.0 + angle_diff;
            if (angle_diff < _angle_judge || angle_diff > (360 - _angle_judge)){

            }
            else if (angle_diff > (180 - _angle_judge) && angle_diff < (180 + _angle_judge)){
                head_angle = std::fmod(head_angle + 180, 360.0);
                head_angle = head_angle >= 0 ? head_angle : 360.0 + head_angle;
            }
            else{
                head_angle = _trackers[i]._final_angle;
            }
        }
        _trackers[i]._head_angle.push_back(head_angle);
        if ((_trackers[i]._time_since_update < _max_age &&
                (_trackers[i]._hits >= _min_hits ||
                _frame_count <= _min_hits)) ||
                ((_trackers[i]._time_since_update < _max_age_new &&
                _trackers[i]._hits >= 10))) {
            float head_final = _trackers[i]._head_angle[_trackers[i]._head_angle.size() - 1];

            //head_final = head_final >= 0 ? head_final : 360.0 + head_final;
            head_final = x_temp[4] >= 0 ? x_temp[4] : 360.0 + x_temp[4];

            if (_trackers[i]._time_since_update < 6){

                //std::cout << head_final  << std::endl;
                //xt::xarray<float> d_conv = {d(0),d(1),x_temp(2),x_temp(3),head_final,x_temp(5),x_temp(6),static_cast<float>(_trackers[i]._label),
                //                            static_cast<float>(_trackers[i]._speed), static_cast<float>(_trackers[i]._id + 1), x_temp(8),
                //                            static_cast<float>(_trackers[i]._hits),0.0,0.0,0.0,0.0};

                float currentindex = _trackers[i].detindex;
                if( _trackers[i]._time_since_update>=1){
                    currentindex = -1;
                }


                xt::xarray<float> d_conv = {d(0),d(1),x_temp(2),x_temp(3),head_final,x_temp(5),x_temp(6),x_temp(7),
                                            static_cast<float>(_trackers[i]._speed), static_cast<float>(_trackers[i]._id + 1), static_cast<float>(_trackers[i]._label),
                                            static_cast<float>(_trackers[i]._hits),currentindex,0.0,0.0,0.0};
                d_conv.reshape({1, 16});
                ret = xt::concatenate(xt::xtuple(ret, d_conv), 0);
            }
        }
        num_tra -= 1;
        if (_trackers[i]._time_since_update > _max_age && _trackers[i]._hits < 10){
            to_del2.push_back(num_tra);

        }
        else if (_trackers[i]._time_since_update > _max_age_new){
            to_del2.push_back(num_tra);
        }
    }

    for (auto num : to_del2){
        _trackers.erase(_trackers.begin() + num);
    }
    to_del2.clear();
    return ret;
}



