#pragma once
#ifndef __POST_PROCESS_H__
#define __POST_PROCESS_H__

#include "cover.h"
#include "cylinde_final.h"
#include "short_long_explore.h"
#include "utile.h"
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

WOODS_SCENE_FINAL post_process_wi_calib(
    vector<Point3f> list_normal_O, vector<int> list_is_broken_O, vector<vector<Point2f>> list_points_uv_O,
    vector<vector<Point3f>> list_points_3d_O, vector<Point3f> list_normal_calib_O,
    vector<vector<Point2f>> list_points_uv_calib_O, vector<vector<Point3f>> list_points_3d_calib_O,
    vector<vector<Point3f>> list_new_points_3d_calib_O, vector<Point3f> list_normal_R, vector<int> list_is_broken_R,
    vector<vector<Point2f>> list_points_uv_R, vector<vector<Point3f>> list_points_3d_R,
    vector<Point3f> list_normal_calib_R, vector<vector<Point2f>> list_points_uv_calib_R,
    vector<vector<Point3f>> list_points_3d_calib_R, vector<vector<Point3f>> list_new_points_3d_calib_R, int h, int w)
{
    WOODS_SCENE_FINAL woods_scene_processed;
    vector<WOOD> woods_O;
    vector<WOOD> woods_O_safe;
    vector<WOOD> woods_O_broken;
    vector<WOOD> woods_R;
    vector<WOOD> woods_R_safe;
    vector<WOOD> woods_R_broken;
    vector<vector<WOOD>> woods_scene;
    vector<vector<WOOD>> woods_scene_safe;
    vector<vector<WOOD>> woods_scene_broken;

    for (int index = 0; index < list_normal_O.size(); index++)
    {
        WOOD wood_current_O;
        wood_current_O.wood_index = index;
        wood_current_O.wood_is_broken = list_is_broken_O[index];
        wood_current_O.wood_normal = list_normal_O[index];
        wood_current_O.wood_points_uv = list_points_uv_O[index];
        wood_current_O.wood_points_3d = list_points_3d_O[index];
        wood_current_O.wood_points_uv_calib = list_points_uv_calib_O[index];
        wood_current_O.wood_points_3d_calib = list_points_3d_calib_O[index];
        wood_current_O.wood_new_points_3d_calib = list_new_points_3d_calib_O[index];
        woods_O.push_back(wood_current_O);
    }
    for (int index = 0; index < list_normal_R.size(); index++)
    {
        WOOD wood_current_R;
        wood_current_R.wood_index = index;
        wood_current_R.wood_is_broken = list_is_broken_R[index];
        wood_current_R.wood_normal = list_normal_R[index];
        wood_current_R.wood_points_uv = list_points_uv_R[index];
        wood_current_R.wood_points_3d = list_points_3d_R[index];
        wood_current_R.wood_points_uv_calib = list_points_uv_calib_R[index];
        wood_current_R.wood_points_3d_calib = list_points_3d_calib_R[index];
        wood_current_R.wood_new_points_3d_calib = list_new_points_3d_calib_R[index];
        woods_R.push_back(wood_current_R);
    }

    woods_scene.push_back(woods_O);
    woods_scene.push_back(woods_R);

    auto start_cover = std::chrono::system_clock::now();

    /*
    1. 在这里添加圆木补缺的函数，返回一个补缺后的woods_scene
    相比于之前，只需要修改每个WOOD结构体中的以下两个元素：
    vector<Point2f> wood_points_uv;
    vector<Point3f> wood_points_3d;
    */
    woods_scene = getallcover(woods_scene);

    auto end_cover = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Cover time= %dms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_cover - start_cover).count());
    auto start_diameter = end_cover;
    /*
    2. 在这里添加圆木长短轴计算的函数
    */

    for (int index = 0; index < woods_scene[0].size(); index++)
    {
        WOOD wood_cur_O = woods_scene[0][index];
        Point3f normal_O = wood_cur_O.wood_normal;
        vector<Point2f> points_uv_O = wood_cur_O.wood_points_uv;
        vector<Point3f> points_3d_O = wood_cur_O.wood_points_3d;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        float min_dist_O = 0.0;
        float max_dist_O = 0.0;
        float max_dist_vert_O = 0.0;
        vector<Point2f> bbox_O;
        vector<Point2f> short_uv_O;
        vector<Point2f> long_uv_O;
        vector<Point2f> long_uv_vert_O;

        auto start = std::chrono::system_clock::now();

        short_long_explore(points_uv_O, points_3d_O, normal_O, bbox_O, short_uv_O, long_uv_O, long_uv_vert_O,
                           min_dist_O, max_dist_O, max_dist_vert_O);

        auto end = std::chrono::system_clock::now();
        zlog_debug(this_zc, "This diameter calculation %dms",
                std::chrono::duration_cast<std::chrono::milliseconds>(end- start).count());

        /*
        cout << "min_dist_O: " << min_dist_O << endl;
        cout << "max_dist_O: " << max_dist_O << endl;
        cout << "max_dist_vert_O: " << max_dist_vert_O << endl;
        */

        int diameter_O = get_diameter(min_dist_O, max_dist_vert_O);

        /*
        Point2f short_1_uv_O = short_uv_O[0];
        Point2f short_2_uv_O = short_uv_O[1];
        Point2f long_1_uv_O = long_uv_O[0];
        Point2f long_2_uv_O = long_uv_O[1];
        Point2f long_1_uv_vert_O = long_uv_vert_O[0];
        Point2f long_2_uv_vert_O = long_uv_vert_O[1];

        cout << "short_1_uv_O: " << short_1_uv_O << endl;
        cout << "short_2_uv_O: " << short_2_uv_O << endl;
        cout << "long_1_uv_O: " << long_1_uv_O << endl;
        cout << "long_2_uv_O: " << long_2_uv_O << endl;
        cout << "long_1_uv_vert_O: " << long_1_uv_vert_O << endl;
        cout << "long_2_uv_vert_O: " << long_2_uv_vert_O << endl;
        */

        wood_cur_O.wood_bbox = bbox_O;
        wood_cur_O.wood_min_dist = min_dist_O;
        wood_cur_O.wood_max_dist = max_dist_O;
        wood_cur_O.wood_max_dist_vert = max_dist_vert_O;
        wood_cur_O.wood_diameter = diameter_O;
        wood_cur_O.wood_short_uv = short_uv_O;
        wood_cur_O.wood_long_uv = long_uv_O;
        wood_cur_O.wood_long_uv_vert = long_uv_vert_O;

        if (wood_cur_O.wood_is_broken == 0)
        {
            woods_O_safe.push_back(wood_cur_O);
        }
        else
        {
            woods_O_broken.push_back(wood_cur_O);
        }
    }

    for (int index = 0; index < woods_scene[1].size(); index++)
    {
        WOOD wood_cur_R = woods_scene[1][index];
        Point3f normal_R = wood_cur_R.wood_normal;
        vector<Point2f> points_uv_R = wood_cur_R.wood_points_uv;
        vector<Point3f> points_3d_R = wood_cur_R.wood_points_3d;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        float min_dist_R = 0.0;
        float max_dist_R = 0.0;
        float max_dist_vert_R = 0.0;
        vector<Point2f> bbox_R;
        vector<Point2f> short_uv_R;
        vector<Point2f> long_uv_R;
        vector<Point2f> long_uv_vert_R;

        short_long_explore(points_uv_R, points_3d_R, normal_R, bbox_R, short_uv_R, long_uv_R, long_uv_vert_R,
                           min_dist_R, max_dist_R, max_dist_vert_R);

        /*
        cout << "min_dist_R: " << min_dist_R << endl;
        cout << "max_dist_R: " << max_dist_R << endl;
        cout << "max_dist_vert_R: " << max_dist_vert_R << endl;
        */

        int diameter_R = get_diameter(min_dist_R, max_dist_vert_R);

        /*
        Point2f short_1_uv_R = short_uv_R[0];
        Point2f short_2_uv_R = short_uv_R[1];
        Point2f long_1_uv_R = long_uv_R[0];
        Point2f long_2_uv_R = long_uv_R[1];
        Point2f long_1_uv_vert_R = long_uv_vert_R[0];
        Point2f long_2_uv_vert_R = long_uv_vert_R[1];

        cout << "short_1_uv_R: " << short_1_uv_R << endl;
        cout << "short_2_uv_R: " << short_2_uv_R << endl;
        cout << "long_1_uv_R: " << long_1_uv_R << endl;
        cout << "long_2_uv_R: " << long_2_uv_R << endl;
        cout << "long_1_uv_vert_R: " << long_1_uv_vert_R << endl;
        cout << "long_2_uv_vert_R: " << long_2_uv_vert_R << endl;
        */

        wood_cur_R.wood_bbox = bbox_R;
        wood_cur_R.wood_min_dist = min_dist_R;
        wood_cur_R.wood_max_dist = max_dist_R;
        wood_cur_R.wood_max_dist_vert = max_dist_vert_R;
        wood_cur_R.wood_diameter = diameter_R;
        wood_cur_R.wood_short_uv = short_uv_R;
        wood_cur_R.wood_long_uv = long_uv_R;
        wood_cur_R.wood_long_uv_vert = long_uv_vert_R;

        if (wood_cur_R.wood_is_broken == 0)
        {
            woods_R_safe.push_back(wood_cur_R);
        }
        else
        {
            woods_R_broken.push_back(wood_cur_R);
        }
    }

    if (woods_O_safe.size() != woods_R_safe.size())
    {
        // cout << "Wood numbers are different! \n";
        gcode = WPP_ERR_UNKNOWN_EXCEPTION; // WOOD_ERR_MATCH_CAL_ERR;
        gerror = "Wood numbers are different";
        zlog_error(this_zc, "o size %d, r size %d, mismatched", woods_O_safe.size(), woods_R_safe.size());
        throw std::runtime_error(__func__);
        // exit(0);
    }

    woods_scene_safe.push_back(woods_O_safe);
    woods_scene_safe.push_back(woods_R_safe);

    woods_scene_broken.push_back(woods_O_broken);
    woods_scene_broken.push_back(woods_R_broken);

    auto end_diameter = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Total diameter calc %dms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_diameter - start_diameter).count());

    auto start_match = end_diameter;
    /*
    3. 在这里添加圆木配对的函数，返回一个配对后的woods_scene
    相比于之前，只需要修改woods_scene[1]中的WOOD结构体的顺序并修改是否是大头即可
    */
    woods_scene_safe = main_cylinde_final_wi(woods_scene_safe, h, w);

    for (int index = 0; index < woods_scene_safe[0].size(); index++)
    {
        int index_wood = index;
        WOOD wood_cur_O = woods_scene_safe[0][index_wood];
        WOOD wood_cur_R = woods_scene_safe[1][index_wood];
        int diameter_O = wood_cur_O.wood_diameter;
        int diameter_R = wood_cur_R.wood_diameter;

        if (diameter_O > diameter_R)
        {
            wood_cur_R.wood_is_big = 0;
        }
        else
        {
            wood_cur_O.wood_is_big = 0;
        }

        woods_scene_safe[0][index_wood] = wood_cur_O;
        woods_scene_safe[1][index_wood] = wood_cur_R;
    }

    auto end_match = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Match time: %dms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_match - start_match).count());
    woods_scene_processed.safe = woods_scene_safe;
    woods_scene_processed.broken = woods_scene_broken;

    return woods_scene_processed;
}

WOODS_SCENE_FINAL post_process_wo_calib(vector<Point3f> list_normal_O, vector<int> list_is_broken_O,
                                        vector<vector<Point2f>> list_points_uv_O,
                                        vector<vector<Point3f>> list_points_3d_O, vector<Point3f> list_normal_R,
                                        vector<int> list_is_broken_R, vector<vector<Point2f>> list_points_uv_R,
                                        vector<vector<Point3f>> list_points_3d_R, int h, int w)
{

    WOODS_SCENE_FINAL woods_scene_processed;
    vector<WOOD> woods_O;
    vector<WOOD> woods_O_safe;
    vector<WOOD> woods_O_broken;
    vector<WOOD> woods_R;
    vector<WOOD> woods_R_safe;
    vector<WOOD> woods_R_broken;
    vector<vector<WOOD>> woods_scene;
    vector<vector<WOOD>> woods_scene_safe;
    vector<vector<WOOD>> woods_scene_broken;

    for (int index = 0; index < list_normal_O.size(); index++)
    {
        WOOD wood_current_O;
        wood_current_O.wood_index = index;
        wood_current_O.wood_is_broken = list_is_broken_O[index];
        wood_current_O.wood_normal = list_normal_O[index];
        wood_current_O.wood_points_uv = list_points_uv_O[index];
        wood_current_O.wood_points_3d = list_points_3d_O[index];
        woods_O.push_back(wood_current_O);
    }
    for (int index = 0; index < list_normal_R.size(); index++)
    {
        WOOD wood_current_R;
        wood_current_R.wood_index = index;
        wood_current_R.wood_is_broken = list_is_broken_R[index];
        wood_current_R.wood_normal = list_normal_R[index];
        wood_current_R.wood_points_uv = list_points_uv_R[index];
        wood_current_R.wood_points_3d = list_points_3d_R[index];
        woods_R.push_back(wood_current_R);
    }

    woods_scene.push_back(woods_O);
    woods_scene.push_back(woods_R);

    auto start_cover = std::chrono::system_clock::now();

    /*
    1. 在这里添加圆木补缺的函数，返回一个补缺后的woods_scene
    相比于之前，只需要修改每个WOOD结构体中的以下两个元素：
    vector<Point2f> wood_points_uv;
    vector<Point3f> wood_points_3d;
    */
    woods_scene = getallcover(woods_scene);

    auto end_cover = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Cover time= %dms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_cover - start_cover).count());
    auto start_diameter = end_cover;
    /*
    2. 在这里添加圆木长短轴计算的函数
    */

    for (int index = 0; index < woods_scene[0].size(); index++)
    {
        WOOD wood_cur_O = woods_scene[0][index];
        Point3f normal_O = wood_cur_O.wood_normal;
        vector<Point2f> points_uv_O = wood_cur_O.wood_points_uv;
        vector<Point3f> points_3d_O = wood_cur_O.wood_points_3d;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        float min_dist_O = 0.0;
        float max_dist_O = 0.0;
        float max_dist_vert_O = 0.0;
        vector<Point2f> bbox_O;
        vector<Point2f> short_uv_O;
        vector<Point2f> long_uv_O;
        vector<Point2f> long_uv_vert_O;

        auto start = std::chrono::system_clock::now();

        short_long_explore(points_uv_O, points_3d_O, normal_O, bbox_O, short_uv_O, long_uv_O, long_uv_vert_O,
                           min_dist_O, max_dist_O, max_dist_vert_O);

        auto end = std::chrono::system_clock::now();
        zlog_debug(this_zc, "This diameter calculation %dms",
                std::chrono::duration_cast<std::chrono::milliseconds>(end- start).count());

        /*
        cout << "min_dist_O: " << min_dist_O << endl;
        cout << "max_dist_O: " << max_dist_O << endl;
        cout << "max_dist_vert_O: " << max_dist_vert_O << endl;
        */

        int diameter_O = get_diameter(min_dist_O, max_dist_vert_O);

        /*
        Point2f short_1_uv_O = short_uv_O[0];
        Point2f short_2_uv_O = short_uv_O[1];
        Point2f long_1_uv_O = long_uv_O[0];
        Point2f long_2_uv_O = long_uv_O[1];
        Point2f long_1_uv_vert_O = long_uv_vert_O[0];
        Point2f long_2_uv_vert_O = long_uv_vert_O[1];

        cout << "short_1_uv_O: " << short_1_uv_O << endl;
        cout << "short_2_uv_O: " << short_2_uv_O << endl;
        cout << "long_1_uv_O: " << long_1_uv_O << endl;
        cout << "long_2_uv_O: " << long_2_uv_O << endl;
        cout << "long_1_uv_vert_O: " << long_1_uv_vert_O << endl;
        cout << "long_2_uv_vert_O: " << long_2_uv_vert_O << endl;
        */

        wood_cur_O.wood_bbox = bbox_O;
        wood_cur_O.wood_min_dist = min_dist_O;
        wood_cur_O.wood_max_dist = max_dist_O;
        wood_cur_O.wood_max_dist_vert = max_dist_vert_O;
        wood_cur_O.wood_diameter = diameter_O;
        wood_cur_O.wood_short_uv = short_uv_O;
        wood_cur_O.wood_long_uv = long_uv_O;
        wood_cur_O.wood_long_uv_vert = long_uv_vert_O;

        if (wood_cur_O.wood_is_broken == 0)
        {
            woods_O_safe.push_back(wood_cur_O);
        }
        else
        {
            woods_O_broken.push_back(wood_cur_O);
        }
    }

    for (int index = 0; index < woods_scene[1].size(); index++)
    {
        WOOD wood_cur_R = woods_scene[1][index];
        Point3f normal_R = wood_cur_R.wood_normal;
        vector<Point2f> points_uv_R = wood_cur_R.wood_points_uv;
        vector<Point3f> points_3d_R = wood_cur_R.wood_points_3d;

        /***************************************************************/
        // 计算长短轴位置和大小
        /***************************************************************/
        float min_dist_R = 0.0;
        float max_dist_R = 0.0;
        float max_dist_vert_R = 0.0;
        vector<Point2f> bbox_R;
        vector<Point2f> short_uv_R;
        vector<Point2f> long_uv_R;
        vector<Point2f> long_uv_vert_R;

        short_long_explore(points_uv_R, points_3d_R, normal_R, bbox_R, short_uv_R, long_uv_R, long_uv_vert_R,
                           min_dist_R, max_dist_R, max_dist_vert_R);

        /*
        cout << "min_dist_R: " << min_dist_R << endl;
        cout << "max_dist_R: " << max_dist_R << endl;
        cout << "max_dist_vert_R: " << max_dist_vert_R << endl;
        */

        int diameter_R = get_diameter(min_dist_R, max_dist_vert_R);

        /*
        Point2f short_1_uv_R = short_uv_R[0];
        Point2f short_2_uv_R = short_uv_R[1];
        Point2f long_1_uv_R = long_uv_R[0];
        Point2f long_2_uv_R = long_uv_R[1];
        Point2f long_1_uv_vert_R = long_uv_vert_R[0];
        Point2f long_2_uv_vert_R = long_uv_vert_R[1];

        cout << "short_1_uv_R: " << short_1_uv_R << endl;
        cout << "short_2_uv_R: " << short_2_uv_R << endl;
        cout << "long_1_uv_R: " << long_1_uv_R << endl;
        cout << "long_2_uv_R: " << long_2_uv_R << endl;
        cout << "long_1_uv_vert_R: " << long_1_uv_vert_R << endl;
        cout << "long_2_uv_vert_R: " << long_2_uv_vert_R << endl;
        */

        wood_cur_R.wood_bbox = bbox_R;
        wood_cur_R.wood_min_dist = min_dist_R;
        wood_cur_R.wood_max_dist = max_dist_R;
        wood_cur_R.wood_max_dist_vert = max_dist_vert_R;
        wood_cur_R.wood_diameter = diameter_R;
        wood_cur_R.wood_short_uv = short_uv_R;
        wood_cur_R.wood_long_uv = long_uv_R;
        wood_cur_R.wood_long_uv_vert = long_uv_vert_R;

        if (wood_cur_R.wood_is_broken == 0)
        {
            woods_R_safe.push_back(wood_cur_R);
        }
        else
        {
            woods_R_broken.push_back(wood_cur_R);
        }
    }

    if (woods_O_safe.size() != woods_R_safe.size())
    {
        // cout << "Wood numbers are different! \n";
        gcode = WPP_ERR_UNKNOWN_EXCEPTION; // WOOD_ERR_MATCH_CAL_ERR;
        gerror = "Wood numbers are different";
        zlog_error(this_zc, "o size %d, r size %d, mismatched", woods_O_safe.size(), woods_R_safe.size());
        throw std::runtime_error(__func__);
        // exit(0);
    }

    woods_scene_safe.push_back(woods_O_safe);
    woods_scene_safe.push_back(woods_R_safe);

    woods_scene_broken.push_back(woods_O_broken);
    woods_scene_broken.push_back(woods_R_broken);

    auto end_diameter = std::chrono::system_clock::now();
    zlog_debug(this_zc, "Total diameter calc %dms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_diameter - start_diameter).count());

    auto start_match = end_diameter;
    /*
    3. 在这里添加圆木配对的函数，返回一个配对后的woods_scene
    相比于之前，只需要修改woods_scene[1]中的WOOD结构体的顺序并修改是否是大头即可
    */
    woods_scene_safe = main_cylinde_final_wo(woods_scene_safe, h, w);

    for (int index = 0; index < woods_scene_safe[0].size(); index++)
    {
        int index_wood = index;
        WOOD wood_cur_O = woods_scene_safe[0][index_wood];
        WOOD wood_cur_R = woods_scene_safe[1][index_wood];
        int diameter_O = wood_cur_O.wood_diameter;
        int diameter_R = wood_cur_R.wood_diameter;

        if (diameter_O > diameter_R)
        {
            wood_cur_R.wood_is_big = 0;
        }
        else
        {
            wood_cur_O.wood_is_big = 0;
        }

        woods_scene_safe[0][index_wood] = wood_cur_O;
        woods_scene_safe[1][index_wood] = wood_cur_R;
    }

    auto end_match = std::chrono::system_clock::now();
    zlog_info(this_zc, "Match time: %dms",
            std::chrono::duration_cast<std::chrono::milliseconds>(end_match - start_match).count());
    woods_scene_processed.safe = woods_scene_safe;
    woods_scene_processed.broken = woods_scene_broken;

    return woods_scene_processed;
}

#endif
