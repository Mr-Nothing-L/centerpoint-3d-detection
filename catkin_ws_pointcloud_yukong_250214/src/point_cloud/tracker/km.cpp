//
// Created by root on 4/14/21.
//

#include "km.h"
#include <xtensor/xview.hpp>
#include <xtensor/xrandom.hpp>
#include <xtensor/xmath.hpp>
#include <xtensor/xadapt.hpp>
#include <xtensor/xstrides.hpp>
#include <xtensor-blas/xlinalg.hpp>

km::KMNode::KMNode(int id, float exception, int match, bool visit):
                    _id(id),
                    _exception(exception),
                    _match(match),
                    _visit(visit){

}

km::KuhnMunkres::KuhnMunkres() {}

km::KuhnMunkres::~KuhnMunkres() {}

void km::KuhnMunkres::set_matrix(xt::xarray<float> &x_y_values) {
    _x_length = x_y_values.shape(0);
    _y_length = x_y_values.shape(1);
    if (_x_length < _y_length){
        _index_x = 0;
        _index_y = 1;
    } else{
        _index_x = 1;
        _index_y = 0;
        x_y_values = xt::transpose(x_y_values);
//        std::cout<<xt::view(x_y_values, 1)<<"\n";
        std::swap(_x_length, _y_length);
    }

    for (int i = 0; i < _x_length; ++i) {
        _xnodes.push_back(km::KMNode(i));
    }

    for (int j = 0; j < _y_length; ++j) {
        _ynodes.push_back(km::KMNode(j));
    }

    _matrix = x_y_values;
    for (int k = 0; k < _x_length; ++k) {
//        std::cout<<xt::amax(xt::view(_matrix, k), 0)(0)<<"\n";
        _xnodes[k]._exception = xt::amax(xt::view(_matrix, k), 0)(0);
    }
}

void km::KuhnMunkres::set_false(std::vector<km::KMNode> &nodes) {
    for (int i = 0; i < nodes.size(); ++i) {
        nodes[i]._visit = false;
    }
}

bool km::KuhnMunkres::dfs(int &i) {
    _xnodes[i]._visit = true;
    for (int j = 0; j < _y_length; ++j) {
        if (!_ynodes[j]._visit){
            float t = _xnodes[i]._exception + _ynodes[j]._exception - _matrix(i, j);
            if (std::abs(t) < zero_threshold){
                _ynodes[j]._visit = true;
//                bool aaaa = dfs(_ynodes[j]._match);
                if (_ynodes[j]._match == match_val || dfs(_ynodes[j]._match)){
                    _xnodes[i]._match = j;
                    _ynodes[j]._match = i;
                    return true;
                }
            } else{
                if (t >= zero_threshold)
                    _minz = std::min(_minz, t);
            }
        }
    }
    return false;
}

void km::KuhnMunkres::change_exception(std::vector<km::KMNode> &nodes, float &change) {
    for (int i = 0; i < nodes.size(); ++i) {
        if (nodes[i]._visit)
            nodes[i]._exception += change;
    }
}

void km::KuhnMunkres::km() {
    for (int i = 0; i < _x_length; ++i) {
        while (true){
            _minz = minz;
            set_false(_xnodes);
            set_false(_ynodes);
            if (dfs(i))
                break;
            auto change = -1 * _minz;
            change_exception(_xnodes, change);
            change_exception(_ynodes, _minz);
        }
    }
}

xt::xarray<int> km::KuhnMunkres::get_connect_result() {
    xt::xarray<int> ret = xt::xarray<int>({{0, 0}});
    for (int i = 0; i < _x_length; ++i) {
        int j = _xnodes[i]._match;
        int x_id = _xnodes[i]._id;
        int y_id = _ynodes[j]._id;
        if (_index_x == 1 and _index_y == 0)
            std::swap(x_id, y_id);
        ret = xt::concatenate(xt::xtuple(ret, xt::xarray<int>({{x_id, y_id}})),0);
    }
//    std::cout<<ret<<"\n";
    return xt::view(ret, xt::range(1, ret.shape(0)));
}


float km::KuhnMunkres::get_max_value_result() {
    float ret = 0;
    for (int i = 0; i < _x_length; ++i) {
        int j = _xnodes[i]._match;
        ret += _matrix(i, j);
    }
    return ret;
}

