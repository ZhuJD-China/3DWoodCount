#pragma once
#ifndef __CROP_AND_FILL_H__
#define __CROP_AND_FILL__

#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include "wpp_def.h"

#define M_PI 3.14159265358979323846

using namespace cv;
using namespace std;

/*通过计算每个裁剪候选区域的最大内切圆半径来判断是否需要裁剪*/
Mat crop_det(Mat canvas, Point2f center_equi, float radius_equi)
{

    Mat canvas_out = canvas.clone();
    Mat crop_candidates = canvas.clone();
    circle(crop_candidates, center_equi, radius_equi, cv::Scalar(0), -1);

    // 轮廓发现与绘制
    vector<vector<cv::Point>> contours_crop_candidates(10000);
    std::vector<cv::Vec4i> vec_4f_candidates(10000);
    // vector<Vec4i>hierarchy(10000);
    // vector<Mat> contours_crop_candidate(10000);//手动分配内存空间大小
    findContours(crop_candidates, contours_crop_candidates, vec_4f_candidates, RETR_LIST, CHAIN_APPROX_NONE);

    for (int i = 0; i < contours_crop_candidates.size(); i++)
    {
        Mat canvas_left = canvas_out.clone();

        Mat crop_candidate = cv::Mat::zeros(crop_candidates.size(), CV_8UC1);
        fillPoly(crop_candidate, contours_crop_candidates[i], cv::Scalar(255));

        double radius_max;
        Point center_max;

        Mat dist =
            Mat::zeros(crop_candidates.size(), CV_32F); // 定义一个Mat对象，存放原图中每个点到该轮廓的距离，为浮点型数据
        distanceTransform(crop_candidate, dist, CV_DIST_L2, CV_DIST_MASK_PRECISE);

        double minVal;
        double maxVal;
        Point maxloc;
        Point minloc;
        minMaxLoc(dist, &minVal, &maxVal, &minloc, &maxloc); // 计算dist中，最大值和最小值，以及其位置坐标
        radius_max = abs(maxVal);                            // 对最大值求绝对值，即为内接圆半径
        center_max = maxloc; // 某点与轮廓距离为最大值，则该点为内接圆圆心
                             // cout << (radius_max / radius_equi) << endl;
        if (radius_max > 0.1 * radius_equi)
        {
            // zlog_debug(this_zc, "Exceeding the threshold for cropping the wood: %lf", radius_max / radius_equi);
            Mat crop_candidate_reverse = cv::Mat::zeros(crop_candidates.size(), CV_8UC1);
            bitwise_not(crop_candidate, crop_candidate_reverse);
            bitwise_and(canvas_left, crop_candidate_reverse, canvas_out);
        }
    }

    return canvas_out;
}

int max_value(int v1, int v2, int v3, int v4)
{
    int result = max(v1, v2);
    result = max(result, v3);
    result = max(result, v4);
    return result;
}

float calc_distance(Point pt1, Point pt2)
{
    int p = pt1.x - pt2.x;
    int q = pt1.y - pt2.y;
    float lea = sqrt(p * p + q * q);
    return lea;
}

Mat rotate(Mat image, Point center, float theta)
{
    Mat dst, M;
    M = getRotationMatrix2D(center, theta, 1.0);
    warpAffine(image, dst, M, image.size());
    return dst;
}

Point cross(Point center, Point pt_border, Mat canvas_add_border)
{
    Point middle;
    middle.x = (int)((center.x + pt_border.x) / 2);
    middle.y = (int)((center.y + pt_border.y) / 2);
    if (abs(center.x - pt_border.x) < 2)
    {
        return middle;
    }
    int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
    if (pixel == 255)
    {
        int left_pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x - 1);
        if (left_pixel == 0)
        {
            return middle;
        }
        else
        {
            return cross(middle, pt_border, canvas_add_border);
        }
    }
    else
    {
        return cross(center, middle, canvas_add_border);
    }
}

/*通过计算每个裁剪候选区域的最大内切圆半径来判断是否需要裁剪*/
Mat fill_notch(Mat canvas_add_border, Point center)
{
    // imshow("canvas_add_border debug", canvas_add_border);
    // 轮廓发现与绘制
    vector<vector<Point>> contours; // 轮廓发现与绘制
    vector<Point> contour;          // 最终轮廓
    findContours(canvas_add_border, contours, RETR_LIST, CHAIN_APPROX_NONE);

    // 寻找面积最大的轮廓
    unsigned long long max_contour = 0;
    double max_area = contourArea(cv::InputArray(contours[0]), false);

    for (unsigned long long i = 1; i < contours.size(); i++)
    {
        double temp_area = contourArea(cv::InputArray(contours[i]), false);
        if (max_area < temp_area)
        {
            max_area = temp_area;
            max_contour = i;
        }
    }

    contour = contours[max_contour];

    // cout << contour << endl;

    // create hull array for convex hull points
    vector<vector<Point>> hull_pts(1);
    // Int type hull
    vector<vector<int>> hull_no_pts(1);
    // Convexity defects
    vector<vector<Vec4i>> defects(1);
    convexHull(Mat(contours[max_contour]), hull_pts[0], true);

    // find int type hull
    convexHull(Mat(contours[max_contour]), hull_no_pts[0], false);

    vector<int> hull_no_pts_0 = hull_no_pts[0];

    sort(hull_no_pts_0.begin(), hull_no_pts_0.end(), greater<int>());

    /*
    for (int i = 0; i < hull_no_pts_0.size(); i++) {
        cout << hull_no_pts_0[i] << endl;
    }
    */

    // get convexity defects
    convexityDefects(Mat(contours[max_contour]), hull_no_pts_0, defects[0]);

    // create a blank image (black image)
    Mat drawing = Mat::zeros(canvas_add_border.size(), CV_8UC3);

    Scalar color_contours = Scalar(0, 255, 0); // green - color for contours
    Scalar color = Scalar(255, 0, 0);          // blue - color for convex hull
                                               // draw ith contour
    drawContours(drawing, contours, max_contour, color_contours, 1, 8, vector<Vec4i>(), 0, Point());
    // draw ith convex hull
    drawContours(drawing, hull_pts, 0, color, 1, 8, vector<Vec4i>(), 0, Point());

    vector<Vec4i>::iterator d = defects[0].begin();

    while (d != defects[0].end())
    {
        Vec4i &v = (*d);
        // if(IndexOfBiggestContour == i)
        {
            int startidx = v[0];
            Point ptStart(contours[max_contour][startidx]); // point of the contour where the defect begins
            int endidx = v[1];
            Point ptEnd(contours[max_contour][endidx]); // point of the contour where the defect ends
            int faridx = v[2];
            Point ptFar(contours[max_contour][faridx]); // the farthest from the convex hull point within the defect
            float depth = v[3] / 256;                   // distance between the farthest point and the convex hull

            // cout << startidx << endidx << faridx << endl;

            float dist_center = calc_distance(ptFar, center);

            if (depth / dist_center > 0.05)
            {
                // cout << "fill the notch: " << depth / dist_center << endl;
                // zlog_info(this_zc, "fill the notch: %f", depth / dist_center);
            }

            // if (depth > 2 && depth < 500)
            if (depth / dist_center > 0.1)
            {
                // cout << "startidx: " << startidx << "  endidx: " << endidx << endl;
                // cout << depth << " " << dist_center << endl;
                line(drawing, ptStart, ptFar, CV_RGB(255, 0, 0), 2);
                line(drawing, ptEnd, ptFar, CV_RGB(0, 255, 0), 2);
                circle(drawing, ptStart, 4, Scalar(255, 0, 0), 2);
                circle(drawing, ptEnd, 4, Scalar(0, 255, 0), 2);
                circle(drawing, ptFar, 4, Scalar(100, 0, 255), 2);

                Mat canvas_part = Mat::zeros(canvas_add_border.size(), CV_8UC1);

                vector<Point> pts;
                if (endidx > startidx)
                {
                    for (int i = startidx; i < (endidx + 1); i++)
                    {
                        pts.push_back(contours[max_contour][i]);
                    }
                }
                else
                {
                    for (int i = startidx; i < contours[max_contour].size(); i++)
                    {
                        pts.push_back(contours[max_contour][i]);
                    }
                    for (int i = 0; i < (endidx + 1); i++)
                    {
                        pts.push_back(contours[max_contour][i]);
                    }
                }
                vector<vector<Point>> ppts;
                ppts.push_back(pts);

                fillPoly(canvas_part, ppts, Scalar(255));

                float angle = 0.0;
                // float dist_center_another = 0.0;
                Mat canvas_add_border_rotate = canvas_add_border.clone();

                /*计算深度是否达到填充1/2的条件*/
                if (ptFar.x == center.x)
                {
                    if (ptFar.y < center.y)
                    {
                        angle = -90.0;
                    }
                    else
                    {
                        angle = 90.0;
                    }
                }
                else
                {
                    int delta_x = ptFar.x - center.x;
                    int delta_y = ptFar.y - center.y;
                    angle = atan((delta_y / delta_x) * 180.0 / M_PI);

                    if (ptFar.x < center.x)
                    {
                        angle += 180.0;
                    }
                }
                canvas_add_border_rotate = rotate(canvas_add_border, center, angle);
                int lower_x = 0;
                int lower_y = center.y;
                Point pt_border_lower = Point(lower_x, lower_y);
                Point cross_lower = cross(center, pt_border_lower, canvas_add_border_rotate);

                float cur_diameter = calc_distance(center, cross_lower) + dist_center;
                // cout << angle << endl;

                if (depth / cur_diameter > 0.1)
                {
                    // cout << "depth ratio bigger than 0.1!!!" << endl;
                    /*计算当前缺陷块*/
                    int mbox_cx = (int)((ptStart.x + ptEnd.x) / 2);
                    int mbox_cy = (int)((ptStart.y + ptEnd.y) / 2);
                    Point mbox_center = Point(mbox_cx, mbox_cy);

                    float angle_line;
                    float mbox_h;
                    float mbox_w;

                    if (ptStart.x != ptEnd.x)
                    {
                        angle_line = atan((ptEnd.y - ptStart.y) / (ptEnd.x - ptStart.x)) * 180.0 / M_PI;
                        mbox_h = depth;
                        mbox_w = calc_distance(ptStart, ptEnd);
                        if (angle_line > 0)
                        {
                            angle_line -= 90;
                            mbox_h = calc_distance(ptStart, ptEnd);
                            mbox_w = depth;
                        }
                    }
                    else
                    {
                        angle_line = 0;
                        mbox_h = calc_distance(ptStart, ptEnd);
                        mbox_w = depth;
                    }
                    // cout << "angle_line: " << angle_line << endl;
                    // 设置一个旋转矩形3个参数分别为：质心（矩形中心），矩形长宽100、50 旋转角度：30 （clockwise）
                    // RotatedRect 函数返回一个旋转矩形对象
                    cv::RotatedRect rRect(mbox_center, cv::Size(mbox_w, mbox_h), angle_line);

                    cv::Point2f ps[4];
                    rRect.points(ps);

                    std::vector<cv::Point> contour_rRect;
                    for (int i = 0; i != 4; ++i)
                    {
                        contour_rRect.emplace_back(cv::Point2i(ps[i]));
                    }

                    fillPoly(canvas_part, contour_rRect, cv::Scalar(0));
                }

                // imshow("canvas_part", canvas_part);

                bitwise_or(canvas_add_border, canvas_part, canvas_add_border); // 按位或操作
            }

            /*printf("start(%d,%d) end(%d,%d), far(%d,%d)\n",
            ptStart.x, ptStart.y, ptEnd.x, ptEnd.y, ptFar.x, ptFar.y);*/
        }
        d++;
    }

    // imshow("drawing", drawing);

    return canvas_add_border;
}

#endif

