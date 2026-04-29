//
// Created by root on 4/14/21.
//

#include "SORT.h"
#include <utility>
#include <xtensor/xnpy.hpp>
#include <xtensor/xbuilder.hpp>
#include <xtensor/xarray.hpp>
#include <xtensor/xrandom.hpp>
#include <xtensor/xmath.hpp>
#include <xtensor/xadapt.hpp>
#include <xtensor/xstrides.hpp>
#include <xtensor-blas/xlinalg.hpp>

xt::xarray<float> sort::corners_nd(xt::xarray<float> &dims, float origin) {
    int ndim = dims.shape(1);
//    std::cout<<dims<<"\n";

    auto shape = xt::ones<int>({ndim}) * 2;
    xt::xarray<float> corners_norm;
    if (ndim == 2){
        corners_norm = xt::zeros<float>({4,2});
        corners_norm(1, 1) = 1;
        corners_norm(2, 0) = 1;
        corners_norm(3, 0) = 1;
        corners_norm(2, 1) = 1;
    } else{
        corners_norm = xt::zeros<float>({8,3});
        corners_norm(4, 0) = 1;
        corners_norm(5, 0) = 1;
        corners_norm(6, 0) = 1;
        corners_norm(7, 0) = 1;
        corners_norm(2, 1) = 1;
        corners_norm(3, 1) = 1;
        corners_norm(6, 1) = 1;
        corners_norm(7, 1) = 1;
        corners_norm(1, 2) = 1;
        corners_norm(2, 2) = 1;
        corners_norm(5, 2) = 1;
        corners_norm(6, 2) = 1;
    }
    corners_norm = corners_norm - origin;
    dims = dims.reshape({-1, 1, ndim});
    corners_norm = corners_norm.reshape({1, int(std::pow(2, ndim)), ndim});
    xt::xarray<float> res = xt::ones<float>({int (dims.shape(0)),int(std::pow(2, ndim)), ndim});
    for (int i = 0; i < res.shape(0); ++i) {
//        std::cout<<xt::view(dims, i) <<"\n";
//        std::cout<<xt::view(corners_norm, 0)<<"\n";
        xt::view(res, i) = xt::view(dims, i) * xt::view(corners_norm, 0);
    }
//    std::cout<<res<<"\n";
    return res;
}

xt::xarray<float> sort::rotation_2d(xt::xarray<float> &corners, const xt::xarray<float> &angles) {

    xt::xarray<float> rot_sin = xt::sin(angles);
    xt::xarray<float> rot_cos = xt::cos(angles);
    rot_cos.reshape({1, -1});
    rot_sin.reshape({1, -1});

    xt::xarray<float> a1 = xt::concatenate(xt::xtuple(rot_cos, -1 * rot_sin), 0);
    a1.reshape({1, a1.shape(0), a1.shape(1)});
    xt::xarray<float> a2 = xt::concatenate(xt::xtuple(rot_sin, rot_cos), 0);
    a2.reshape({1, a2.shape(0), a2.shape(1)});
    xt::xarray<float> rot_mat_T = xt::concatenate(xt::xtuple(a1, a2), 0);
//    std::cout<<rot_mat_T<<"\n";

//    xt::dump_npy("/data/second_cpp2/npy_test_corners.npy", corners);
//    xt::dump_npy("/data/second_cpp2/npy_test_rot_math_t.npy", rot_mat_T);
    for (int i = 0; i < corners.shape(0); ++i) {
        xt::xarray<float> a_ = xt::view(corners, i);
        xt::xarray<float> b_ = xt::view(rot_mat_T, xt::all(), xt::all(), i);
        xt::view(corners, i) = xt::linalg::dot(a_, b_);
    }
//    std::cout<<corners<<"\n";
    return corners;
}

xt::xarray<float> sort::center_to_corner_box2d(xt::xarray<float> &centers, xt::xarray<float> &dims,
                                               xt::xarray<float> &angles, float origin) {
//    std::cout<<dims<<"\n";
    xt::xarray<float> corners = sort::corners_nd(dims, origin);

    if (angles.size())
        corners = sort::rotation_2d(corners, angles);

    centers.reshape({-1, 1, 2});
    corners += centers;
//    std::cout<<corners<<"\n";
    return corners;
}

xt::xarray<float> sort::corner_to_standup_nd(xt::xarray<float> &boxes_corner) {
    xt::xarray<int> box_shape = xt::adapt(boxes_corner.shape());
    assert(box_shape.size() == 3);
    xt::xarray<float> standup_boxes1 = xt::amin(boxes_corner, 1);
//    std::cout<<standup_boxes1<<"\n";
    xt::xarray<float> standup_boxes2 = xt::amax(boxes_corner, 1);
//    std::cout<<standup_boxes2<<"\n";
//    std::cout<<xt::concatenate(xt::xtuple(standup_boxes1, standup_boxes2), 1)<<"\n";
    return xt::concatenate(xt::xtuple(standup_boxes1, standup_boxes2), 1);
}

std::pair<xt::xarray<float>, xt::xarray<float>> sort::rotate_nms_cc(xt::xarray<float> &dets,
                                                                    xt::xarray<float> &trackers) {
    xt::xarray<float> t1 = xt::view(trackers, xt::all(), xt::range(0, 2));
    xt::xarray<float> t2 = xt::view(trackers, xt::all(), xt::range(2, 4));
    xt::xarray<float> t3 = xt::view(trackers, xt::all(), 4);
    xt::xarray<float> trackers_corners = sort::center_to_corner_box2d(t1, t2, t3);
    xt::xarray<float> trackers_standup = sort::corner_to_standup_nd(trackers_corners);
//    std::cout<<trackers_standup<<"\n";
    xt::xarray<float> d1 = xt::view(dets, xt::all(), xt::range(0, 2));
    xt::xarray<float> d2 = xt::view(dets, xt::all(), xt::range(2, 4));
    xt::xarray<float> d3 = xt::view(dets, xt::all(), 4);
    xt::xarray<float> dets_corners = sort::center_to_corner_box2d(d1, d2, d3);
    xt::xarray<float> dets_standup = sort::corner_to_standup_nd(dets_corners);
//    std::cout<<dets_standup<<"\n";
    return sort::iou_jit_new(dets_standup, trackers_standup, 0.0);
}


float sort::cal_angle(std::vector<xt::xarray<float>> &state_list, float &thresh) {
//    for (auto iii : state_list){
//        std::cout<<iii<<"\n";
//    }
    auto dis_x = state_list[state_list.size() - 1](0, 0) - state_list[0](0, 0);
    auto dis_y = state_list[state_list.size() - 1](0, 1) - state_list[0](0, 1);
    auto dis_len = std::sqrt(dis_x * dis_x + dis_y * dis_y);
    float dis_angle;
    if (dis_len > thresh){
        dis_angle = std::acos(dis_x / dis_len) * 180 / M_PI  - 180;
        if (dis_y > 0)
            dis_angle = 90 - dis_angle;
        else
            dis_angle = 90 - (360 - dis_angle);
        dis_angle = std::fmod(dis_angle, 360.0);
//        dis_angle = dis_angle >= 0 ? dis_angle : 360.0 + dis_angle;
    } else{
        dis_angle = None;
    }
    return dis_angle;
}