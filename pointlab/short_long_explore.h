#pragma once
#ifndef __SHORT_LONG_EXPLORE_H__
#define __SHORT_LONG_EXPLORE_H__

#include "crop_and_fill.h"
#include "cross_pts.h"
#include "rotation_3d.h"
#include "wpp_def.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include <stdlib.h>
#define M_PI 3.14159265358979323846

using namespace cv;
using namespace std;

int calc_min(vector<Point> cross_lowers, vector<Point> cross_uppers)
{
    float min_dist = 10000;
    int min_dist_index = 0;
    for (int i = 0; i < 180; i++)
    {
        float dist_cur = calc_distance(cross_lowers[i], cross_uppers[i]);
        if (dist_cur <= min_dist)
        {
            min_dist = dist_cur;
            min_dist_index = i;
        }
    }
    return min_dist_index;
}

int calc_max(vector<Point> cross_lowers, vector<Point> cross_uppers)
{
    float max_dist = 0;
    int max_dist_index = 0;
    for (int i = 0; i < 180; i++)
    {
        float dist_cur = calc_distance(cross_lowers[i], cross_uppers[i]);
        if (dist_cur >= max_dist)
        {
            max_dist = dist_cur;
            max_dist_index = i;
        }
    }
    return max_dist_index;
}

int get_diameter(float min_dist, float max_dist_vert)
{
    int diameter = 0;
    float diameter_f = (min_dist + max_dist_vert) / 2;
    diameter = floor(diameter_f);
    if (diameter % 2 == 0)
    {
        return diameter;
    }
    else
    {
        return diameter + 1;
    }
};

void contour_info(Mat canvas, vector<Point> &contour)
{
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> vec_4f;
    findContours(canvas, contours, vec_4f, cv::RETR_LIST, cv::CHAIN_APPROX_NONE);

    if (contours.empty())
    {
        // 打印错误信息

        // cout << "No contour detected!!!" << endl;
        gcode = WPP_ERR_CONTOURS_ZERO;
        gerror = "No contour detected";
        zlog_error(this_zc, "No contour detected!!!");
        throw std::runtime_error("6103/没有检测到轮廓.");
        // exit(100);
    }

    // 寻找面积最大的轮廓
    int max_contour = 0;
    double max_area = contourArea(cv::InputArray(contours[0]), false);

    for (int i = 0; i < contours.size(); i++)
    {
        double temp_area = contourArea(cv::InputArray(contours[i]), false);
        if (max_area < temp_area)
        {
            max_area = temp_area;
            max_contour = i;
        }
    }

    contour = contours[max_contour];
}

void short_explore(vector<Point2f> points_uv, vector<Point3f> points_3d, Point3f normal,
        vector<Point2f> &bbox, vector<Point2f> &short_uv, float &min_dist)
{
    /*
    参数说明：
    points_uv：图像上轮廓坐标加载为二维浮点数数组
    points_3d：空间三维轮廓坐标加载为三维浮点数数组
    normal：平面法向量加载为三维浮点数向量
    short_uv：图像上最短轴两个端点的坐标
    long_uv：图像上最长轴两个端点的坐标
    long_uv_vert：图像上与最短轴垂直的轴的两个端点的坐标
    min_dist：图像上最短轴实际长度
    max_dist = 图像上最长轴实际长度
    max_dist_vert = 图像上与最短轴垂直的轴的实际长度
    */
    float rot_theta = calc_rot_angle(normal);
    Point3f cp = CrossProduct(normal, Point3f(0, 0, 1));

    /*把原始三维坐标空间旋转至Z坐标一致的平面*/
    vector<Point3f> points_3d_rotated = rotation_3d(points_3d, cp, rot_theta);

    /*计算二维坐标的上界和下界*/
    float points_uv_left = points_uv[0].x;
    float points_uv_right = points_uv[0].x;
    float points_uv_top = points_uv[0].y;
    float points_uv_bottom = points_uv[0].y;

    find_bbox_2d(points_uv, points_uv_left, points_uv_top, points_uv_right, points_uv_bottom);

    bbox.push_back(Point2f(points_uv_left, points_uv_top));
    bbox.push_back(Point2f(points_uv_right, points_uv_bottom));

    /*计算旋转前三维坐标的上界和下界*/
    float points_3d_left = points_3d[0].x;
    float points_3d_right = points_3d[0].x;
    float points_3d_top = points_3d[0].y;
    float points_3d_bottom = points_3d[0].y;

    find_bbox_3d(points_3d, points_3d_left, points_3d_top, points_3d_right, points_3d_bottom);

    /*
    cout << "points_3d_left: " << points_3d_left << endl;
    cout << "points_3d_top: " << points_3d_top << endl;
    cout << "points_3d_right: " << points_3d_right << endl;
    cout << "points_3d_bottom: " << points_3d_bottom << endl;
    */

    /*计算旋转后三维坐标的上界和下界*/
    float points_3d_rotated_left = points_3d_rotated[0].x;
    float points_3d_rotated_right = points_3d_rotated[0].x;
    float points_3d_rotated_top = points_3d_rotated[0].y;
    float points_3d_rotated_bottom = points_3d_rotated[0].y;
    float points_3d_rotated_near = points_3d_rotated[0].z;
    float points_3d_rotated_far = points_3d_rotated[0].z;

    find_bbox_3d_2(points_3d_rotated, points_3d_rotated_left, points_3d_rotated_top, points_3d_rotated_right,
                   points_3d_rotated_bottom, points_3d_rotated_near, points_3d_rotated_far);

    /*
    cout << "points_3d_rotated_left: " << points_3d_rotated_left << endl;
    cout << "points_3d_rotated_top: " << points_3d_rotated_top << endl;
    cout << "points_3d_rotated_right: " << points_3d_rotated_right << endl;
    cout << "points_3d_rotated_bottom: " << points_3d_rotated_bottom << endl;
    cout << "points_3d_rotated_near: " << points_3d_rotated_near << endl;
    cout << "points_3d_rotated_far: " << points_3d_rotated_far << endl;
    */

    // 此处可以设置生成二值掩码的大小，对计算效率有一定的影响
    int height_fix = 360;
    float factor = (float)(height_fix - 1) / (points_3d_rotated_bottom - points_3d_rotated_top);
    // cout << "resize_factor: " << factor << endl;
    int width_fix = (int)((points_3d_rotated_right - points_3d_rotated_left) * factor + 1);

    /*
    cout << "width_fix: " << width_fix << endl;
    cout << "height_fix: " << height_fix << endl;
    */

    vector<Point> points_3d_rotated_resized =
        points_3d_rotated_resize(points_3d_rotated, points_3d_rotated_left, points_3d_rotated_top, factor);

    Mat canvas = Mat::zeros(height_fix, width_fix, CV_8UC1);

    vector<vector<Point>> points_3d_rotated_resized_en;
    points_3d_rotated_resized_en.push_back(points_3d_rotated_resized);

    fillPoly(canvas, points_3d_rotated_resized_en, Scalar(255));

#if 0
    // imshow("canvas_origin", canvas);

    // 生成初始端面轮廓信息
    vector<Point> contour_0;
    contour_info(canvas, contour_0);

    Moments mu_0;
    mu_0 = moments(contour_0, false); // 获得轮廓的最高达三阶所有矩

    Point2f center_equi_0;
    center_equi_0 = Point2f(static_cast<float>(mu_0.m10 / mu_0.m00),
                            static_cast<float>(mu_0.m01 / mu_0.m00)); // 质心的 X,Y 坐标：(m10/m00, m01/m00)

    double area_0 = contourArea(contour_0);
    double radius_equi_0 = sqrt(area_0 / M_PI);

    /***************************************************************/
    // 计算是否需要裁剪
    /***************************************************************/
    Mat canvas_crop = crop_det(canvas, center_equi_0, radius_equi_0);
    // imshow("canvas_crop", canvas_crop);

    // 生成第一端面轮廓信息
    vector<Point> contour_1;
    contour_info(canvas_crop, contour_1);

    Moments mu_1;
    mu_1 = moments(contour_1, false); // 获得轮廓的最高达三阶所有矩

    Point2f center_equi_1;
    center_equi_1 = Point2f(static_cast<float>(mu_1.m10 / mu_1.m00),
                            static_cast<float>(mu_1.m01 / mu_1.m00)); // 质心的 X,Y 坐标：(m10/m00, m01/m00)

    Point center_equi_1_int;
    center_equi_1_int.x = (int)center_equi_1.x;
    center_equi_1_int.y = (int)center_equi_1.y;

    /***************************************************************/
    // 计算是否需要填充
    /***************************************************************/
    Mat canvas_crop_fill = fill_notch(canvas_crop, center_equi_1_int);
    // imshow("canvas_crop_fill", canvas_crop_fill);
#endif

    // 生成第二端面轮廓信息
    vector<Point> contour_2;
    // contour_info(canvas_crop_fill, contour_2);
    contour_info(canvas, contour_2);

    Moments mu_2;
    mu_2 = moments(contour_2, false); // 获得轮廓的最高达三阶所有矩

    Point2f center_equi_2;
    center_equi_2 = Point2f(static_cast<float>(mu_2.m10 / mu_2.m00),
                            static_cast<float>(mu_2.m01 / mu_2.m00)); // 质心的 X,Y 坐标：(m10/m00, m01/m00)

    /***************************************************************/
    // 二值掩码边界扩充，使宽高一样大
    /***************************************************************/
    // int h_canvas = canvas_crop_fill.rows;
    // int w_canvas = canvas_crop_fill.cols;
    int h_canvas = canvas.rows;
    int w_canvas = canvas.cols;
    int center_x = (int)center_equi_2.x;
    int center_y = (int)center_equi_2.y;
    int h_w = max_value(center_x + 3, center_y + 3, h_canvas + 2 - center_y, w_canvas + 2 - center_x);
    int top_add = h_w - center_y;
    int bottom_add = h_w - (h_canvas - 1 - center_y);
    int left_add = h_w - center_x;
    int right_add = h_w - (w_canvas - 1 - center_x);

    Mat canvas_add_border;
    // copyMakeBorder(canvas_crop_fill, canvas_add_border, top_add, bottom_add, left_add, right_add,
    copyMakeBorder(canvas, canvas_add_border, top_add, bottom_add, left_add, right_add,
                   cv::BorderTypes::BORDER_CONSTANT, cv::Scalar(0)); // 指定常量像素填充

    Point center;
    center.x = center_x + left_add;
    center.y = center_y + top_add;

    /***************************************************************/
    // 计算二值掩码360度轮廓点
    /***************************************************************/
    vector<vector<Point>> cross_pts = generate_points(canvas_add_border, center, left_add, top_add);
    // cout << "cross_lowers: " << cross_pts[0] << endl;

    /***************************************************************/
    // 计算二值掩码360度轮廓点生成的短轴和长轴下标
    /***************************************************************/
    int min_dist_index = calc_min(cross_pts[0], cross_pts[1]);

    /***************************************************************/
    // 计算二值掩码360度轮廓点生成的短轴和长轴实际长度
    /***************************************************************/
    min_dist = calc_distance(cross_pts[0][min_dist_index], cross_pts[1][min_dist_index]) / factor + 0.002f;

    Point3f short_1_3d_rotated;
    short_1_3d_rotated.x = cross_pts[0][min_dist_index].x / factor + points_3d_rotated_left;
    short_1_3d_rotated.y = cross_pts[0][min_dist_index].y / factor + points_3d_rotated_top;
    short_1_3d_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f short_1_3d = RotateByVector(short_1_3d_rotated, cp, -rot_theta);
    Point3f short_2_3d_rotated;
    short_2_3d_rotated.x = cross_pts[1][min_dist_index].x / factor + points_3d_rotated_left;
    short_2_3d_rotated.y = cross_pts[1][min_dist_index].y / factor + points_3d_rotated_top;
    short_2_3d_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f short_2_3d = RotateByVector(short_2_3d_rotated, cp, -rot_theta);
    Point2f point_uv_ref = points_uv[0];
    Point3f point_3d_ref = points_3d[0];

    Point2f short_1_uv = find_uv(short_1_3d, point_uv_ref, point_3d_ref);
    Point2f short_2_uv = find_uv(short_2_3d, point_uv_ref, point_3d_ref);
#if 0
    Point2f short_1_uv = find_uv(short_1_3d, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
    Point2f short_2_uv = find_uv(short_2_3d, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
#endif
    short_uv.push_back(short_1_uv);
    short_uv.push_back(short_2_uv);
}

int debug = 1;
#define WOOD_DIR_RESULT "./result/"

void short_long_explore(int index, vector<Point2f> points_uv, vector<Point3f> points_3d, Point3f normal, vector<Point2f> &bbox,
        vector<Point2f> &short_uv, vector<Point2f> &long_uv, vector<Point2f> &long_uv_vert,
        float &min_dist, float &max_dist, float &max_dist_vert)
{
    /*
       参数说明：
       points_uv：图像上轮廓坐标加载为二维浮点数数组
       points_3d：空间三维轮廓坐标加载为三维浮点数数组
       normal：平面法向量加载为三维浮点数向量
       short_uv：图像上最短轴两个端点的坐标
       long_uv：图像上最长轴两个端点的坐标
       long_uv_vert：图像上与最短轴垂直的轴的两个端点的坐标
       min_dist：图像上最短轴实际长度
       max_dist = 图像上最长轴实际长度
       max_dist_vert = 图像上与最短轴垂直的轴的实际长度
     */
    float rot_theta = calc_rot_angle(normal);
    Point3f cp = CrossProduct(normal, Point3f(0, 0, 1));

    /*
       cout << "rot_theta:" << rot_theta << endl;
       cout << "cp:" << cp << endl;
     */

    /*把原始三维坐标空间旋转至Z坐标一致的平面*/
    vector<Point3f> points_3d_rotated = rotation_3d(points_3d, cp, rot_theta);
    // cout << "points_3d_rotated: " << points_3d_rotated << endl;

    /*计算二维坐标的上界和下界*/
    float points_uv_left = points_uv[0].x;
    float points_uv_right = points_uv[0].x;
    float points_uv_top = points_uv[0].y;
    float points_uv_bottom = points_uv[0].y;

    find_bbox_2d(points_uv, points_uv_left, points_uv_top, points_uv_right, points_uv_bottom);

    bbox.push_back(Point2f(points_uv_left, points_uv_top));
    bbox.push_back(Point2f(points_uv_right, points_uv_bottom));

    /*
       cout << "points_uv_left: " << points_uv_left << endl;
       cout << "points_uv_top: " << points_uv_top << endl;
       cout << "points_uv_right: " << points_uv_right << endl;
       cout << "points_uv_bottom: " << points_uv_bottom << endl;
     */

    /*计算旋转前三维坐标的上界和下界*/
    float points_3d_left = points_3d[0].x;
    float points_3d_right = points_3d[0].x;
    float points_3d_top = points_3d[0].y;
    float points_3d_bottom = points_3d[0].y;

    find_bbox_3d(points_3d, points_3d_left, points_3d_top, points_3d_right, points_3d_bottom);

    /*
       cout << "points_3d_left: " << points_3d_left << endl;
       cout << "points_3d_top: " << points_3d_top << endl;
       cout << "points_3d_right: " << points_3d_right << endl;
       cout << "points_3d_bottom: " << points_3d_bottom << endl;
     */

    /*计算旋转后三维坐标的上界和下界*/
    float points_3d_rotated_left = points_3d_rotated[0].x;
    float points_3d_rotated_right = points_3d_rotated[0].x;
    float points_3d_rotated_top = points_3d_rotated[0].y;
    float points_3d_rotated_bottom = points_3d_rotated[0].y;
    float points_3d_rotated_near = points_3d_rotated[0].z;
    float points_3d_rotated_far = points_3d_rotated[0].z;

    find_bbox_3d_2(points_3d_rotated, points_3d_rotated_left, points_3d_rotated_top, points_3d_rotated_right,
            points_3d_rotated_bottom, points_3d_rotated_near, points_3d_rotated_far);

    /*
       cout << "points_3d_rotated_left: " << points_3d_rotated_left << endl;
       cout << "points_3d_rotated_top: " << points_3d_rotated_top << endl;
       cout << "points_3d_rotated_right: " << points_3d_rotated_right << endl;
       cout << "points_3d_rotated_bottom: " << points_3d_rotated_bottom << endl;
       cout << "points_3d_rotated_near: " << points_3d_rotated_near << endl;
       cout << "points_3d_rotated_far: " << points_3d_rotated_far << endl;
     */

    // 此处可以设置生成二值掩码的大小，对计算效率有一定的影响
    int height_fix = 360;
    float factor = (float)(height_fix - 1) / (points_3d_rotated_bottom - points_3d_rotated_top);
    // cout << "resize_factor: " << factor << endl;
    int width_fix = (int)((points_3d_rotated_right - points_3d_rotated_left) * factor + 1);

    /*
       cout << "width_fix: " << width_fix << endl;
       cout << "height_fix: " << height_fix << endl;
     */

    vector<Point> points_3d_rotated_resized =
        points_3d_rotated_resize(points_3d_rotated, points_3d_rotated_left, points_3d_rotated_top, factor);

    Mat canvas = Mat::zeros(height_fix, width_fix, CV_8UC1);

    vector<vector<Point>> points_3d_rotated_resized_en;
    points_3d_rotated_resized_en.push_back(points_3d_rotated_resized);

    fillPoly(canvas, points_3d_rotated_resized_en, Scalar(255));

    // imshow("canvas_origin", canvas);
    if (debug == 1) {
        if (canvas.empty())
            zlog_error(this_zc, "canvas is empty");
        else
            imwrite(WOOD_DIR_RESULT + to_string(index) + "_canvas.jpg", canvas);
    }

#if 0
    // 生成初始端面轮廓信息
    vector<Point> contour_0;
    contour_info(canvas, contour_0);

    Moments mu_0;
    mu_0 = moments(contour_0, false); // 获得轮廓的最高达三阶所有矩

    Point2f center_equi_0;
    center_equi_0 = Point2f(static_cast<float>(mu_0.m10 / mu_0.m00),
            static_cast<float>(mu_0.m01 / mu_0.m00)); // 质心的 X,Y 坐标：(m10/m00, m01/m00)

    double area_0 = contourArea(contour_0);
    double radius_equi_0 = sqrt(area_0 / M_PI);

    /***************************************************************/
    // 计算是否需要裁剪
    /***************************************************************/
    Mat canvas_crop = crop_det(canvas, center_equi_0, radius_equi_0);
    // imshow("canvas_crop", canvas_crop);
    if (debug == 1) {
        if (canvas_crop.empty())
            zlog_error(this_zc, "canvas_crop is empty");
        else
            imwrite(WOOD_DIR_RESULT + to_string(index) + "_canvas_crop.jpg", canvas_crop);
    }

    // 生成第一端面轮廓信息
    vector<Point> contour_1;
    contour_info(canvas_crop, contour_1);

    Moments mu_1;
    mu_1 = moments(contour_1, false); // 获得轮廓的最高达三阶所有矩

    Point2f center_equi_1;
    center_equi_1 = Point2f(static_cast<float>(mu_1.m10 / mu_1.m00),
            static_cast<float>(mu_1.m01 / mu_1.m00)); // 质心的 X,Y 坐标：(m10/m00, m01/m00)

    Point center_equi_1_int;
    center_equi_1_int.x = (int)center_equi_1.x;
    center_equi_1_int.y = (int)center_equi_1.y;

    /***************************************************************/
    // 计算是否需要填充
    /***************************************************************/
    Mat canvas_crop_fill = fill_notch(canvas_crop, center_equi_1_int);
    // imshow("canvas_crop_fill", canvas_crop_fill);
    if (debug == 1) {
        if (canvas_crop_fill.empty())
            zlog_error(this_zc, "canvas_crop_fill is empty");
        else
            imwrite(WOOD_DIR_RESULT + to_string(index) + "_canvas_crop_fill.jpg", canvas_crop_fill);
    }
#endif

    // 生成第二端面轮廓信息
    vector<Point> contour_2;
    // contour_info(canvas_crop_fill, contour_2);
    contour_info(canvas, contour_2);

    Moments mu_2;
    mu_2 = moments(contour_2, false); // 获得轮廓的最高达三阶所有矩

    Point2f center_equi_2;
    center_equi_2 = Point2f(static_cast<float>(mu_2.m10 / mu_2.m00),
            static_cast<float>(mu_2.m01 / mu_2.m00)); // 质心的 X,Y 坐标：(m10/m00, m01/m00)

    /***************************************************************/
    // 二值掩码边界扩充，使宽高一样大
    /***************************************************************/
    // int h_canvas = canvas_crop_fill.rows;
    // int w_canvas = canvas_crop_fill.cols;
    int h_canvas = canvas.rows;
    int w_canvas = canvas.cols;
    int center_x = (int)center_equi_2.x;
    int center_y = (int)center_equi_2.y;
    int h_w = max_value(center_x + 3, center_y + 3, h_canvas + 2 - center_y, w_canvas + 2 - center_x);
    int top_add = h_w - center_y;
    int bottom_add = h_w - (h_canvas - 1 - center_y);
    int left_add = h_w - center_x;
    int right_add = h_w - (w_canvas - 1 - center_x);

    Mat canvas_add_border;
    // copyMakeBorder(canvas_crop_fill, canvas_add_border, top_add, bottom_add, left_add, right_add,
    copyMakeBorder(canvas, canvas_add_border, top_add, bottom_add, left_add, right_add,
            cv::BorderTypes::BORDER_CONSTANT, cv::Scalar(0)); // 指定常量像素填充
    // imshow("canvas_add_border", canvas_add_border);
    // cout << "canvas_add_border_size: " << canvas_add_border.size() << endl;

    Point center;
    center.x = center_x + left_add;
    center.y = center_y + top_add;

    /***************************************************************/
    // 计算二值掩码360度轮廓点
    /***************************************************************/
    vector<vector<Point>> cross_pts = generate_points(canvas_add_border, center, left_add, top_add);
    // cout << "cross_lowers: " << cross_pts[0] << endl;

    /***************************************************************/
    // 计算二值掩码360度轮廓点生成的短轴和长轴下标
    /***************************************************************/
    int min_dist_index = calc_min(cross_pts[0], cross_pts[1]);
    int max_dist_index = calc_max(cross_pts[0], cross_pts[1]);
    int max_dist_index_vert = 0;
    if (min_dist_index < 90)
    {
        max_dist_index_vert = min_dist_index + 90;
    }
    else
    {
        max_dist_index_vert = min_dist_index - 90;
    }

    // cout << "min_dist_index: " << min_dist_index << endl;
    // cout << "max_dist_index: " << max_dist_index << endl;
    // cout << "max_dist_index_vert: " << max_dist_index_vert << endl;

#if 0
    if (debug == 1) {
        if (!canvas_crop_fill.empty()) {
            Mat canvas_crop_fill_show;//定义目标图像
            cvtColor(canvas_crop_fill, canvas_crop_fill_show, COLOR_GRAY2BGR);
            if (canvas_crop_fill_show.empty())
                zlog_error(this_zc, "canvas_crop_fill_show is empty");
            else {
                line(canvas_crop_fill_show, cross_pts[0][min_dist_index],
                        cross_pts[1][min_dist_index], CV_RGB(0, 255, 0), 1, cv::LINE_AA);
                circle(canvas_crop_fill_show, cross_pts[0][min_dist_index],
                        4, Scalar(0, 255, 0), 1, cv::LINE_AA);
                circle(canvas_crop_fill_show, cross_pts[1][min_dist_index],
                        4, Scalar(0, 255, 0), 1, cv::LINE_AA);

                line (canvas_crop_fill_show, cross_pts[0][max_dist_index],
                        cross_pts[1][max_dist_index], CV_RGB(0, 0, 255), 1, cv::LINE_AA);
                circle(canvas_crop_fill_show, cross_pts[0][max_dist_index],
                        4, Scalar(0, 0, 255), 1, cv::LINE_AA);
                circle(canvas_crop_fill_show, cross_pts[1][max_dist_index],
                        4, Scalar(0, 0, 255), 1, cv::LINE_AA);

                line (canvas_crop_fill_show, cross_pts[0][max_dist_index_vert],
                        cross_pts[1][max_dist_index_vert], CV_RGB(255, 0, 255), 1, cv::LINE_AA);
                circle(canvas_crop_fill_show, cross_pts[0][max_dist_index_vert],
                        4, Scalar(255, 0, 255), 1, cv::LINE_AA);
                circle(canvas_crop_fill_show, cross_pts[1][max_dist_index_vert],
                        4, Scalar(255, 0, 255), 1, cv::LINE_AA);

                imwrite(WOOD_DIR_RESULT + to_string(index) + "_canvas_crop_fill_show.jpg", canvas_crop_fill_show);
            }
        }
    }
#endif

    /***************************************************************/
    // 计算二值掩码360度轮廓点生成的短轴和长轴实际长度
    /***************************************************************/
    min_dist = calc_distance(cross_pts[0][min_dist_index], cross_pts[1][min_dist_index]) / factor;
    max_dist = calc_distance(cross_pts[0][max_dist_index], cross_pts[1][max_dist_index]) / factor;
    max_dist_vert = calc_distance(cross_pts[0][max_dist_index_vert], cross_pts[1][max_dist_index_vert]) / factor;

    /***************************************************************/
    // 图像平面可视化长短轴位置
    /***************************************************************/
    Point3f short_1_3d_rotated;
    short_1_3d_rotated.x = cross_pts[0][min_dist_index].x / factor + points_3d_rotated_left;
    short_1_3d_rotated.y = cross_pts[0][min_dist_index].y / factor + points_3d_rotated_top;
    short_1_3d_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f short_1_3d = RotateByVector(short_1_3d_rotated, cp, -rot_theta);
    Point3f short_2_3d_rotated;
    short_2_3d_rotated.x = cross_pts[1][min_dist_index].x / factor + points_3d_rotated_left;
    short_2_3d_rotated.y = cross_pts[1][min_dist_index].y / factor + points_3d_rotated_top;
    short_2_3d_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f short_2_3d = RotateByVector(short_2_3d_rotated, cp, -rot_theta);
    Point3f long_1_3d_rotated;
    long_1_3d_rotated.x = cross_pts[0][max_dist_index].x / factor + points_3d_rotated_left;
    long_1_3d_rotated.y = cross_pts[0][max_dist_index].y / factor + points_3d_rotated_top;
    long_1_3d_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f long_1_3d = RotateByVector(long_1_3d_rotated, cp, -rot_theta);
    Point3f long_2_3d_rotated;
    long_2_3d_rotated.x = cross_pts[1][max_dist_index].x / factor + points_3d_rotated_left;
    long_2_3d_rotated.y = cross_pts[1][max_dist_index].y / factor + points_3d_rotated_top;
    long_2_3d_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f long_2_3d = RotateByVector(long_2_3d_rotated, cp, -rot_theta);
    Point3f long_1_3d_vert_rotated;
    long_1_3d_vert_rotated.x = cross_pts[0][max_dist_index_vert].x / factor + points_3d_rotated_left;
    long_1_3d_vert_rotated.y = cross_pts[0][max_dist_index_vert].y / factor + points_3d_rotated_top;
    long_1_3d_vert_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f long_1_3d_vert = RotateByVector(long_1_3d_vert_rotated, cp, -rot_theta);
    Point3f long_2_3d_vert_rotated;
    long_2_3d_vert_rotated.x = cross_pts[1][max_dist_index_vert].x / factor + points_3d_rotated_left;
    long_2_3d_vert_rotated.y = cross_pts[1][max_dist_index_vert].y / factor + points_3d_rotated_top;
    long_2_3d_vert_rotated.z = (points_3d_rotated_near + points_3d_rotated_far) / 2;
    Point3f long_2_3d_vert = RotateByVector(long_2_3d_vert_rotated, cp, -rot_theta);

    Point2f point_uv_ref = points_uv[0];
    Point3f point_3d_ref = points_3d[0];

    Point2f short_1_uv = find_uv(short_1_3d, point_uv_ref, point_3d_ref);
    Point2f short_2_uv = find_uv(short_2_3d, point_uv_ref, point_3d_ref);
    Point2f long_1_uv = find_uv(long_1_3d, point_uv_ref, point_3d_ref);
    Point2f long_2_uv = find_uv(long_2_3d, point_uv_ref, point_3d_ref);
    Point2f long_1_uv_vert = find_uv(long_1_3d_vert, point_uv_ref, point_3d_ref);
    Point2f long_2_uv_vert = find_uv(long_2_3d_vert, point_uv_ref, point_3d_ref);
#if 0
    Point2f short_1_uv = find_uv(short_1_3d, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
    Point2f short_2_uv = find_uv(short_2_3d, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
    Point2f long_1_uv = find_uv(long_1_3d, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
    Point2f long_2_uv = find_uv(long_2_3d, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
    Point2f long_1_uv_vert = find_uv(long_1_3d_vert, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
    Point2f long_2_uv_vert = find_uv(long_2_3d_vert, points_uv_left, points_uv_right, points_uv_top, points_uv_bottom,
            points_3d_left, points_3d_right, points_3d_top, points_3d_bottom);
#endif

    short_uv.push_back(short_1_uv);
    short_uv.push_back(short_2_uv);
    long_uv.push_back(long_1_uv);
    long_uv.push_back(long_2_uv);
    long_uv_vert.push_back(long_1_uv_vert);
    long_uv_vert.push_back(long_2_uv_vert);
}

#endif
