#pragma once
#ifndef __VISUALIZATION_H__
#define __VISUALIZATION_H__

#include "cover.h"
#include "cylinde_final.h"
#include "short_long_explore.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>

using namespace cv;
using namespace std;

void result_visualization(WOODS_SCENE_FINAL woods_scene_processed, Mat img_O, Mat img_R, string save_path_img_O,
                          string save_path_img_R, string save_path_scene)
{
    /*
    // 画出匹配好的两面的圆木
    */
    for (int index = 0; index < woods_scene_processed.safe[0].size(); index++)
    {

        cout << "Working on the " << index << " wood......" << endl;

        WOOD wood_cur_O = woods_scene_processed.safe[0][index];

        vector<Point2f> points_uv_O = wood_cur_O.wood_points_uv;

        for (int i = 0; i < points_uv_O.size(); i++)
        {
            circle(img_O, points_uv_O[i], 4, Scalar(0, 255, 255), 2);
        }

        /***************************************************************/
        // 计算二维坐标的上界和下界
        /***************************************************************/
        vector<Point2f> bbox_O = wood_cur_O.wood_bbox;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        cout << "min_dist_O: " << wood_cur_O.wood_min_dist << endl;
        cout << "max_dist_O: " << wood_cur_O.wood_max_dist << endl;
        cout << "max_dist_vert_O: " << wood_cur_O.wood_max_dist_vert << endl;

        int diameter_O = wood_cur_O.wood_diameter;

        Point2f short_1_uv_O = wood_cur_O.wood_short_uv[0];
        Point2f short_2_uv_O = wood_cur_O.wood_short_uv[1];
        Point2f long_1_uv_O = wood_cur_O.wood_long_uv[0];
        Point2f long_2_uv_O = wood_cur_O.wood_long_uv[1];
        Point2f long_1_uv_vert_O = wood_cur_O.wood_long_uv_vert[0];
        Point2f long_2_uv_vert_O = wood_cur_O.wood_long_uv_vert[1];

        // cout << "short_uv_O: " << wood_cur_O.wood_short_uv << endl;
        // cout << "long_uv_O: " << wood_cur_O.wood_long_uv << endl;
        // cout << "long_uv_vert_O: " << wood_cur_O.wood_long_uv_vert << endl;

        /***************************************************************/
        // 最短轴为绿色
        // 与最短轴垂直的长轴为紫色
        /***************************************************************/
        line(img_O, short_1_uv_O, short_2_uv_O, CV_RGB(0, 255, 0), 4);
        circle(img_O, short_1_uv_O, 4, Scalar(0, 255, 0), 4);
        circle(img_O, short_2_uv_O, 4, Scalar(0, 255, 0), 4);
        line(img_O, long_1_uv_vert_O, long_2_uv_vert_O, CV_RGB(255, 0, 255), 4);
        circle(img_O, long_1_uv_vert_O, 4, Scalar(255, 0, 255), 4);
        circle(img_O, long_2_uv_vert_O, 4, Scalar(255, 0, 255), 4);

        WOOD wood_cur_R = woods_scene_processed.safe[1][index];
        cout << "Wood index: " << wood_cur_O.wood_index << " " << wood_cur_R.wood_index << endl;

        vector<Point2f> points_uv_R = wood_cur_R.wood_points_uv;

        for (int i = 0; i < points_uv_R.size(); i++)
        {
            circle(img_R, points_uv_R[i], 4, Scalar(0, 255, 255), 2);
        }

        /***************************************************************/
        // 计算二维坐标的上界和下界
        /***************************************************************/
        vector<Point2f> bbox_R = wood_cur_R.wood_bbox;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        cout << "min_dist_R: " << wood_cur_R.wood_min_dist << endl;
        cout << "max_dist_R: " << wood_cur_R.wood_max_dist << endl;
        cout << "max_dist_vert_R: " << wood_cur_R.wood_max_dist_vert << endl;

        int diameter_R = wood_cur_R.wood_diameter;

        Point2f short_1_uv_R = wood_cur_R.wood_short_uv[0];
        Point2f short_2_uv_R = wood_cur_R.wood_short_uv[1];
        Point2f long_1_uv_R = wood_cur_R.wood_long_uv[0];
        Point2f long_2_uv_R = wood_cur_R.wood_long_uv[1];
        Point2f long_1_uv_vert_R = wood_cur_R.wood_long_uv_vert[0];
        Point2f long_2_uv_vert_R = wood_cur_R.wood_long_uv_vert[1];

        cout << "short_uv_R: " << wood_cur_R.wood_short_uv << endl;
        cout << "long_uv_R: " << wood_cur_R.wood_long_uv << endl;
        cout << "long_uv_vert_R: " << wood_cur_R.wood_long_uv_vert << endl;

        /***************************************************************/
        // 最短轴为绿色
        // 与最短轴垂直的长轴为紫色
        /***************************************************************/
        line(img_R, short_1_uv_R, short_2_uv_R, CV_RGB(0, 255, 0), 4);
        circle(img_R, short_1_uv_R, 4, Scalar(0, 255, 0), 4);
        circle(img_R, short_2_uv_R, 4, Scalar(0, 255, 0), 4);
        line(img_R, long_1_uv_vert_R, long_2_uv_vert_R, CV_RGB(255, 0, 255), 4);
        circle(img_R, long_1_uv_vert_R, 4, Scalar(255, 0, 255), 4);
        circle(img_R, long_2_uv_vert_R, 4, Scalar(255, 0, 255), 4);

        string show_O = to_string(index + 1) + "-" + to_string(diameter_O) + "-";

        if (wood_cur_O.wood_is_big == 1)
        {
            show_O += 'B';
        }
        else
        {
            show_O += 'S';
        }

        // 在图片上显示顺序、径级、大小头
        putText(img_O, show_O, bbox_O[0], FONT_HERSHEY_SIMPLEX, 1.5, Scalar(0, 0, 255), 4, 8);
        rectangle(img_O, bbox_O[0], bbox_O[1], Scalar(255, 0, 0), 4, 8, 0); // 蓝色矩形镶边

        string show_R = to_string(index + 1) + "-" + to_string(diameter_R) + "-";

        if (wood_cur_R.wood_is_big == 1)
        {
            show_R += 'B';
        }
        else
        {
            show_R += 'S';
        }

        // 在图片上显示顺序、径级、大小头
        putText(img_R, show_R, bbox_R[0], FONT_HERSHEY_SIMPLEX, 1.5, Scalar(0, 0, 255), 4, 8);
        rectangle(img_R, bbox_R[0], bbox_R[1], Scalar(255, 0, 0), 4, 8, 0); // 蓝色矩形镶边
    }

    /*
    // 画出O这面的断木
    */
    for (int index = 0; index < woods_scene_processed.broken[0].size(); index++)
    {
        cout << "Working on the " << index << " wood......" << endl;

        WOOD wood_cur_O = woods_scene_processed.broken[0][index];

        vector<Point2f> points_uv_O = wood_cur_O.wood_points_uv;

        for (int i = 0; i < points_uv_O.size(); i++)
        {
            circle(img_O, points_uv_O[i], 4, Scalar(0, 255, 255), 2);
        }

        /***************************************************************/
        // 计算二维坐标的上界和下界
        /***************************************************************/
        vector<Point2f> bbox_O = wood_cur_O.wood_bbox;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        cout << "min_dist_O: " << wood_cur_O.wood_min_dist << endl;
        cout << "max_dist_O: " << wood_cur_O.wood_max_dist << endl;
        cout << "max_dist_vert_O: " << wood_cur_O.wood_max_dist_vert << endl;

        int diameter_O = wood_cur_O.wood_diameter;

        Point2f short_1_uv_O = wood_cur_O.wood_short_uv[0];
        Point2f short_2_uv_O = wood_cur_O.wood_short_uv[1];
        Point2f long_1_uv_O = wood_cur_O.wood_long_uv[0];
        Point2f long_2_uv_O = wood_cur_O.wood_long_uv[1];
        Point2f long_1_uv_vert_O = wood_cur_O.wood_long_uv_vert[0];
        Point2f long_2_uv_vert_O = wood_cur_O.wood_long_uv_vert[1];

        // cout << "short_uv_O: " << wood_cur_O.wood_short_uv << endl;
        // cout << "long_uv_O: " << wood_cur_O.wood_long_uv << endl;
        // cout << "long_uv_vert_O: " << wood_cur_O.wood_long_uv_vert << endl;

        /***************************************************************/
        // 最短轴为绿色
        // 与最短轴垂直的长轴为紫色
        /***************************************************************/
        line(img_O, short_1_uv_O, short_2_uv_O, CV_RGB(0, 255, 0), 4);
        circle(img_O, short_1_uv_O, 4, Scalar(0, 255, 0), 4);
        circle(img_O, short_2_uv_O, 4, Scalar(0, 255, 0), 4);
        line(img_O, long_1_uv_vert_O, long_2_uv_vert_O, CV_RGB(255, 0, 255), 4);
        circle(img_O, long_1_uv_vert_O, 4, Scalar(255, 0, 255), 4);
        circle(img_O, long_2_uv_vert_O, 4, Scalar(255, 0, 255), 4);

        string show_O =
            to_string(index + 1 + woods_scene_processed.safe[0].size()) + "-" + to_string(diameter_O) + "-broken";

        // 在图片上显示顺序、径级、大小头
        putText(img_O, show_O, bbox_O[0], FONT_HERSHEY_SIMPLEX, 1.5, Scalar(0, 0, 255), 4, 8);
        rectangle(img_O, bbox_O[0], bbox_O[1], Scalar(255, 255, 0), 4, 8, 0); // 蓝色矩形镶边
    }

    /*
    // 画出R这面的断木
    */
    for (int index = 0; index < woods_scene_processed.broken[1].size(); index++)
    {
        WOOD wood_cur_R = woods_scene_processed.broken[1][index];

        vector<Point2f> points_uv_R = wood_cur_R.wood_points_uv;

        for (int i = 0; i < points_uv_R.size(); i++)
        {
            circle(img_R, points_uv_R[i], 4, Scalar(0, 255, 255), 2);
        }

        /***************************************************************/
        // 计算二维坐标的上界和下界
        /***************************************************************/
        vector<Point2f> bbox_R = wood_cur_R.wood_bbox;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        cout << "min_dist_R: " << wood_cur_R.wood_min_dist << endl;
        cout << "max_dist_R: " << wood_cur_R.wood_max_dist << endl;
        cout << "max_dist_vert_R: " << wood_cur_R.wood_max_dist_vert << endl;

        int diameter_R = wood_cur_R.wood_diameter;

        Point2f short_1_uv_R = wood_cur_R.wood_short_uv[0];
        Point2f short_2_uv_R = wood_cur_R.wood_short_uv[1];
        Point2f long_1_uv_R = wood_cur_R.wood_long_uv[0];
        Point2f long_2_uv_R = wood_cur_R.wood_long_uv[1];
        Point2f long_1_uv_vert_R = wood_cur_R.wood_long_uv_vert[0];
        Point2f long_2_uv_vert_R = wood_cur_R.wood_long_uv_vert[1];

        cout << "short_uv_R: " << wood_cur_R.wood_short_uv << endl;
        cout << "long_uv_R: " << wood_cur_R.wood_long_uv << endl;
        cout << "long_uv_vert_R: " << wood_cur_R.wood_long_uv_vert << endl;

        /***************************************************************/
        // 最短轴为绿色
        // 与最短轴垂直的长轴为紫色
        /***************************************************************/
        line(img_R, short_1_uv_R, short_2_uv_R, CV_RGB(0, 255, 0), 4);
        circle(img_R, short_1_uv_R, 4, Scalar(0, 255, 0), 4);
        circle(img_R, short_2_uv_R, 4, Scalar(0, 255, 0), 4);
        line(img_R, long_1_uv_vert_R, long_2_uv_vert_R, CV_RGB(255, 0, 255), 4);
        circle(img_R, long_1_uv_vert_R, 4, Scalar(255, 0, 255), 4);
        circle(img_R, long_2_uv_vert_R, 4, Scalar(255, 0, 255), 4);

        string show_R =
            to_string(index + 1 + woods_scene_processed.safe[1].size()) + "-" + to_string(diameter_R) + "-broken";

        // 在图片上显示顺序、径级、大小头
        putText(img_R, show_R, bbox_R[0], FONT_HERSHEY_SIMPLEX, 1.5, Scalar(0, 0, 255), 4, 8);
        rectangle(img_R, bbox_R[0], bbox_R[1], Scalar(255, 255, 0), 4, 8, 0); // 蓝色矩形镶边
    }

    // 保存图片:
    // imwrite(save_path_img_O, img_O);
    // imwrite(save_path_img_R, img_R);

    // 整个场景结果呈现在一张图上
    int height = img_O.rows;
    int width = img_O.cols;
    // 创建目标Mat
    Mat result;
    result.create(height, width + width + 10, img_O.type());
    Mat r1 = result(Rect(0, 0, width, height));
    img_O.copyTo(r1);
    Mat r2 = result(Rect(width + 10, 0, width, height));
    img_R.copyTo(r2);

    // imshow("result", result);
    imwrite(save_path_scene, result);
}

#endif