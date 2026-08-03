#pragma once
#ifndef __SAVE_TO_JSON_H__
#define __SAVE_TO_JSON__

#include "utile.h"
#include "json/json.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>

using namespace std;
using namespace cv;

void load_data_wi_calib(string json_dir, string json_dir_calib, vector<Point3f> &list_normal,
                        vector<int> &list_is_broken, vector<vector<Point2f>> &list_points_uv,
                        vector<vector<Point3f>> &list_points_3d, vector<Point3f> &list_normal_calib,
                        vector<vector<Point2f>> &list_points_uv_calib, vector<vector<Point3f>> &list_points_3d_calib,
                        vector<vector<Point3f>> &list_new_points_3d_calib)
{
    ifstream ifs_O;
    ifs_O.open(json_dir);
    if (!ifs_O.is_open())
    {
        cout << "Open failed! \n";
    }

    ifstream ifs_calib_O;
    ifs_calib_O.open(json_dir_calib);
    if (!ifs_calib_O.is_open())
    {
        cout << "Open failed! \n";
    }

    Json::Reader reader_O;
    Json::Value root_O;
    if (!reader_O.parse(ifs_O, root_O, false))
    {
        cout << "Parse failed! \n";
    }

    Json::Reader reader_calib_O;
    Json::Value root_calib_O;
    if (!reader_calib_O.parse(ifs_calib_O, root_calib_O, false))
    {
        cout << "Parse failed! \n";
    }

    cout << "root length: " << root_O["data"].size() << endl;
    cout << "root_calib length: " << root_calib_O["data"].size() << endl;

    for (int index = 0; index < root_O["data"].size(); index++)
    {
        int index_wood = index;
        cout << "*************************" << index_wood << "*************************" << endl;

        /*
        这里是把润泽部分的输出加载进来分别以下面方式保存：
        normal：平面法向量加载为三维浮点数向量
        points_uv：图像上轮廓坐标加载为二维浮点数数组
        points_3d：空间三维轮廓坐标加载为三维浮点数数组
        */

        Point3f normal = Point3f(root_O["data"][index_wood]["normal"][0].asFloat(),
                                 root_O["data"][index_wood]["normal"][1].asFloat(),
                                 root_O["data"][index_wood]["normal"][2].asFloat());
        Point3f normal_calib = Point3f(root_calib_O["data"][index_wood]["normal"][0].asFloat(),
                                       root_calib_O["data"][index_wood]["normal"][1].asFloat(),
                                       root_calib_O["data"][index_wood]["normal"][2].asFloat());

        int is_broken = root_O["data"][index_wood]["is_broken"].asInt();

        vector<Point2f> points_uv;
        vector<Point3f> points_3d;
        vector<Point2f> points_uv_calib;
        vector<Point3f> points_3d_calib;
        vector<Point3f> new_points_3d_calib;

        cout << "length of the annotation uv: " << root_O["data"][index_wood]["points_uv"].size() << endl;
        cout << "length of the annotation xyz: " << root_O["data"][index_wood]["points_xyz"].size() << endl;

        for (int i = 0; i < root_O["data"][index_wood]["points_uv"].size(); i++)
        {
            Point2f point_uv;
            Point3f point_3d;
            point_uv = Point2f(root_O["data"][index_wood]["points_uv"][i][0].asInt(),
                               root_O["data"][index_wood]["points_uv"][i][1].asInt());
            if (root_O["data"][index_wood]["points_xyz"][i][2].asFloat() > 100)
            {
                point_3d = Point3f(root_O["data"][index_wood]["points_xyz"][i][0].asFloat(),
                                   root_O["data"][index_wood]["points_xyz"][i][1].asFloat(),
                                   root_O["data"][index_wood]["points_xyz"][i][2].asFloat());
            }
            else
            {
                point_3d = Point3f(root_O["data"][index_wood]["points_xyz"][i][0].asFloat() * 100,
                                   root_O["data"][index_wood]["points_xyz"][i][1].asFloat() * 100,
                                   root_O["data"][index_wood]["points_xyz"][i][2].asFloat() * 100);
            }

            if (point_uv != Point2f(0, 0))
            {
                points_uv.push_back(point_uv);
                points_3d.push_back(point_3d);
            }

            // points_uv.push_back(point_uv);
            // points_3d.push_back(point_3d);
        }

        for (int i = 0; i < root_calib_O["data"][index_wood]["points_uv"].size(); i++)
        {
            Point2f point_uv_calib;
            Point3f point_3d_calib;
            Point3f new_point_3d_calib;

            point_uv_calib = Point2f(root_calib_O["data"][index_wood]["points_uv"][i][0].asInt(),
                                     root_calib_O["data"][index_wood]["points_uv"][i][1].asInt());
            if (root_calib_O["data"][index_wood]["points_xyz"][i][2].asFloat() > 100)
            {
                point_3d_calib = Point3f(root_calib_O["data"][index_wood]["points_xyz"][i][0].asFloat(),
                                         root_calib_O["data"][index_wood]["points_xyz"][i][1].asFloat(),
                                         root_calib_O["data"][index_wood]["points_xyz"][i][2].asFloat());
                new_point_3d_calib = Point3f(root_calib_O["data"][index_wood]["newpoints_xyz"][i][0].asFloat(),
                                             root_calib_O["data"][index_wood]["newpoints_xyz"][i][1].asFloat(),
                                             root_calib_O["data"][index_wood]["newpoints_xyz"][i][2].asFloat());
            }
            else
            {
                point_3d_calib = Point3f(root_calib_O["data"][index_wood]["points_xyz"][i][0].asFloat() * 100,
                                         root_calib_O["data"][index_wood]["points_xyz"][i][1].asFloat() * 100,
                                         root_calib_O["data"][index_wood]["points_xyz"][i][2].asFloat() * 100);
                new_point_3d_calib = Point3f(root_calib_O["data"][index_wood]["newpoints_xyz"][i][0].asFloat() * 100,
                                             root_calib_O["data"][index_wood]["newpoints_xyz"][i][1].asFloat() * 100,
                                             root_calib_O["data"][index_wood]["newpoints_xyz"][i][2].asFloat() * 100);
            }
            if (point_uv_calib != Point2f(0, 0))
            {
                points_uv_calib.push_back(point_uv_calib);
                points_3d_calib.push_back(point_3d_calib);
                new_points_3d_calib.push_back(new_point_3d_calib);
            }

            // points_uv_calib.push_back(point_uv_calib);
            // points_3d_calib.push_back(point_3d_calib);
            // new_points_3d_calib.push_back(new_point_3d_calib);
        }

        list_normal.push_back(normal);
        list_is_broken.push_back(is_broken);
        list_normal_calib.push_back(normal_calib);
        list_points_uv.push_back(points_uv);
        list_points_uv_calib.push_back(points_uv_calib);
        list_points_3d.push_back(points_3d);
        list_points_3d_calib.push_back(points_3d_calib);
        list_new_points_3d_calib.push_back(new_points_3d_calib);
    }
}

void load_data_wo_calib(string json_dir, vector<Point3f> &list_normal, vector<int> &list_is_broken,
                        vector<vector<Point2f>> &list_points_uv, vector<vector<Point3f>> &list_points_3d)
{
    ifstream ifs_O;
    ifs_O.open(json_dir);
    if (!ifs_O.is_open())
    {
        cout << "Open failed! \n";
    }

    Json::Reader reader_O;
    Json::Value root_O;
    if (!reader_O.parse(ifs_O, root_O, false))
    {
        cout << "Parse failed! \n";
    }

    cout << "root length: " << root_O["data"].size() << endl;

    for (int index = 0; index < root_O["data"].size(); index++)
    {
        int index_wood = index;
        cout << "*************************" << index_wood << "*************************" << endl;

        /*
        这里是把润泽部分的输出加载进来分别以下面方式保存：
        normal：平面法向量加载为三维浮点数向量
        points_uv：图像上轮廓坐标加载为二维浮点数数组
        points_3d：空间三维轮廓坐标加载为三维浮点数数组
        */

        Point3f normal = Point3f(root_O["data"][index_wood]["normal"][0].asFloat(),
                                 root_O["data"][index_wood]["normal"][1].asFloat(),
                                 root_O["data"][index_wood]["normal"][2].asFloat());
        int is_broken = root_O["data"][index_wood]["is_broken"].asInt();
        cout << is_broken << endl;

        vector<Point2f> points_uv;
        vector<Point3f> points_3d;

        cout << "length of the annotation uv: " << root_O["data"][index_wood]["points_uv"].size() << endl;
        cout << "length of the annotation xyz: " << root_O["data"][index_wood]["points_xyz"].size() << endl;

        for (int i = 0; i < root_O["data"][index_wood]["points_uv"].size(); i++)
        {
            Point2f point_uv;
            Point3f point_3d;
            point_uv = Point2f(root_O["data"][index_wood]["points_uv"][i][0].asInt(),
                               root_O["data"][index_wood]["points_uv"][i][1].asInt());
            if (root_O["data"][index_wood]["points_xyz"][i][2].asFloat() > 100)
            {
                point_3d = Point3f(root_O["data"][index_wood]["points_xyz"][i][0].asFloat(),
                                   root_O["data"][index_wood]["points_xyz"][i][1].asFloat(),
                                   root_O["data"][index_wood]["points_xyz"][i][2].asFloat());
            }
            else
            {
                point_3d = Point3f(root_O["data"][index_wood]["points_xyz"][i][0].asFloat() * 100,
                                   root_O["data"][index_wood]["points_xyz"][i][1].asFloat() * 100,
                                   root_O["data"][index_wood]["points_xyz"][i][2].asFloat() * 100);
            }
            if (point_uv != Point2f(0, 0))
            {
                points_uv.push_back(point_uv);
                points_3d.push_back(point_3d);
            }
            // points_uv.push_back(point_uv);
            // points_3d.push_back(point_3d);
        }

        list_normal.push_back(normal);
        list_is_broken.push_back(is_broken);
        list_points_uv.push_back(points_uv);
        list_points_3d.push_back(points_3d);
    }
}

void writeFileJson(string file_path, vector<WOOD> woods)
{
    // 根节点
    Json::Value root;

    for (int index_wood = 0; index_wood < woods.size(); index_wood++)
    {
        // 子节点
        Json::Value wood_child;

        // 子节点属性
        wood_child["wood_index"] = Json::Value(woods[index_wood].wood_index);
        wood_child["wood_min_dist"] = Json::Value(woods[index_wood].wood_min_dist);
        wood_child["wood_max_dist"] = Json::Value(woods[index_wood].wood_max_dist);
        wood_child["wood_max_dist_vert"] = Json::Value(woods[index_wood].wood_max_dist_vert);
        wood_child["wood_diameter"] = Json::Value(woods[index_wood].wood_diameter);
        wood_child["wood_is_big"] = Json::Value(woods[index_wood].wood_is_big);

        for (int i = 0; i < woods[index_wood].wood_short_uv.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_short_uv[i].x);
            v.append(woods[index_wood].wood_short_uv[i].y);
            wood_child["wood_short_uv"].append(v);
        }

        for (int i = 0; i < woods[index_wood].wood_long_uv.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_long_uv[i].x);
            v.append(woods[index_wood].wood_long_uv[i].y);
            wood_child["wood_long_uv"].append(v);
        }

        for (int i = 0; i < woods[index_wood].wood_long_uv_vert.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_long_uv_vert[i].x);
            v.append(woods[index_wood].wood_long_uv_vert[i].y);
            wood_child["wood_long_uv_vert"].append(v);
        }

        for (int i = 0; i < woods[index_wood].wood_points_uv.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_points_uv[i].x);
            v.append(woods[index_wood].wood_points_uv[i].y);
            wood_child["wood_points_uv"].append(v);
        }

        for (int i = 0; i < woods[index_wood].wood_points_3d.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_points_3d[i].x);
            v.append(woods[index_wood].wood_points_3d[i].y);
            v.append(woods[index_wood].wood_points_3d[i].z);
            wood_child["wood_points_3d"].append(v);
        }

        for (int i = 0; i < woods[index_wood].wood_points_uv_calib.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_points_uv_calib[i].x);
            v.append(woods[index_wood].wood_points_uv_calib[i].y);
            wood_child["wood_points_uv_calib"].append(v);
        }

        for (int i = 0; i < woods[index_wood].wood_points_3d_calib.size(); i++)
        {
            Json::Value v;
            v.append(woods[index_wood].wood_points_3d_calib[i].x);
            v.append(woods[index_wood].wood_points_3d_calib[i].y);
            v.append(woods[index_wood].wood_points_3d_calib[i].z);
            wood_child["wood_points_3d_calib"].append(v);
        }

        // 子节点挂到根节点上
        root["data"].append(wood_child);
    }
    // 直接输出
    // cout << "FastWriter:" << endl;
    // Json::FastWriter fw;
    // cout << fw.write(root) << endl << endl;

    // 缩进输出
    cout << "StyledWriter:" << endl;
    Json::StyledWriter sw;
    // cout << sw.write(root) << endl << endl;

    // 输出到文件
    ofstream os;
    os.open(file_path, std::ios::out | std::ios::app);
    if (!os.is_open())
        cout << "ERROR：can not find or create the file with path:" << file_path << endl;
    os << sw.write(root);
    os.close();
}

#endif
