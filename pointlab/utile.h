#pragma once
#ifndef __UTILE_H__
#define __UTILE__

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <math.h>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include "wpp_def.h"

#define _USE_MATH_DEFINES
using namespace std;
using namespace cv;

struct WOOD
{ // 声明一个结构体类型WOOD
    int wood_index;
    float wood_min_dist = 0.0;
    float wood_max_dist = 0.0;
    float wood_max_dist_vert = 0.0;
    float broken_len = 0.0;
    float wood_conf;
    int wood_diameter = 100;
    int wood_is_big = 1;
    int wood_is_broken = 0;
    int wood_op = 0;
    int wood_has_code = 0;
    int wood_has_stamp = 0;
    Point3f wood_normal;
    vector<Point2f> wood_bbox; // (left, top), (right, bottom)
    vector<Point2f> wood_short_uv;
    vector<Point2f> wood_long_uv;
    vector<Point2f> wood_long_uv_vert;
    vector<Point2f> wood_points_uv;
    vector<Point3f> wood_points_3d;
    vector<Point2f> wood_points_uv_calib;
    vector<Point3f> wood_points_3d_calib;
    vector<Point3f> wood_new_points_3d_calib;
};

struct WOODS_SCENE_FINAL
{ // 声明一个结构体类型WOODS
    vector<vector<WOOD>> safe;
    vector<vector<WOOD>> broken;
};

template <class T> inline T max_all(vector<T> input)
{
    return *max_element(input.begin(), input.end());
}

template <class T> inline T min_all(vector<T> input)
{
    return *min_element(input.begin(), input.end());
}

#endif
