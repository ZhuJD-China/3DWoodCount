#pragma once
#ifndef __COVER_H__
#define __COVER_H__

#include <algorithm>
#include <fstream>
#include <iostream>
#include <opencv2/imgproc/types_c.h>
#include <opencv2/opencv.hpp>
#include <string>
#include <time.h>
#include <vector>
#define _USE_MATH_DEFINES
#include "utile.h"
#include <math.h>
using namespace std;
using namespace cv;

inline float get_length_single(float pi_x, float pi_y, float pj_x, float pj_y)
{
    return sqrt(pow(pi_x - pj_x, 2) + pow(pi_y - pj_y, 2));
}

inline float get_length_single2(float pi_x, float pi_y, float pj_x, float pj_y)
{
    return abs(pi_x - pj_x) + abs(pi_y - pj_y);
}

vector<float> max_point_xyz(vector<vector<Point3f>> inputss)
{
    float min_x = inputss[0][0].x;
    float max_x = inputss[0][0].x;
    float min_y = inputss[0][0].y;
    float max_y = inputss[0][0].y;
    float min_z = inputss[0][0].z;
    float max_z = inputss[0][0].z;
    for (auto inputs : inputss)
    {
        for (auto input : inputs)
        {
            if (min_x > input.x)
                min_x = input.x;
            if (max_x < input.x)
                max_x = input.x;
            if (min_y > input.y)
                min_y = input.y;
            if (max_y < input.y)
                max_y = input.y;
            if (min_z > input.z)
                min_z = input.z;
            if (max_z < input.z)
                max_z = input.z;
        }
    }
    vector<float> tm;
    tm.push_back(min_x);
    tm.push_back(max_x);
    tm.push_back(min_y);
    tm.push_back(max_y);
    tm.push_back(min_z);
    tm.push_back(max_z);
    return tm;
}

void conva(vector<Point2f> point, vector<int> &hull_index, bool &point_clock_wise)
{
    convexHull(point, hull_index, true, false);
    // auto maxPosition = max_element(hull_index.begin(), hull_index.end());
    // int max_index = max_all(hull_index);
    // int min_index = min_all(hull_index);
    // cout << "max:" << max_index << endl;
    // auto minPosition = min_element(hull_index.begin(), hull_index.end());
    // cout << "min:" << min_index << endl;
    int sequence_ascending = 0;
    int sequence_descending = 0;
    for (int i = 0; i < hull_index.size() - 1; i++)
    {
        if (hull_index[i] > hull_index[i + 1])
            sequence_descending++;
        else
            sequence_ascending++;
    }
    if (sequence_ascending >= sequence_descending)
    {
        std::sort(hull_index.begin(), hull_index.end());
        point_clock_wise = true;
    }
    else
    {
        std::sort(hull_index.rbegin(), hull_index.rend());
        reverse(hull_index.begin(), hull_index.end());
        point_clock_wise = false;
    }

    // if ((hull_index[0] > hull_index[1] && hull_index[0] != max_index) || (
    //	hull_index[1] != min_index && (hull_index[0] == max_index) || hull_index[
    //		0] == min_index && hull_index[1] == max_index))
    //{
    //	reverse(hull_index.begin(), hull_index.end());
    //	point_clock_wise = false;
    // }
    // else
    //{
    //	point_clock_wise = true;
    // }
}

void get_length(vector<Point2f> point, int k_1, int k_2, float &length, vector<Point2f> &xy)
{
    if (k_1 < k_2)
    {
        for (int i = k_1; i < k_2; i++)
        {
            length += get_length_single(point[i].x, point[i].y, point[i + 1].x, point[i + 1].y);
            xy.push_back(point[i]);
        }
    }
    else
    {
        int n = point.size();
        for (int i = k_1; i < n + k_2; i++)
        {
            length += get_length_single(point[i % n].x, point[i % n].y, point[(i + 1) % n].x, point[(i + 1) % n].y);
            xy.push_back(point[i % n]);
        }
    }
    xy.push_back(point[k_2]);
}

void seek_st_and_ed(vector<int> tmp, vector<Point2f> point, float &length, vector<Point2f> &xy)
{
    // cout << tmp.size();
    // cout << point.size();
    int tmp_max = max_all(tmp);
    int tmp_min = min_all(tmp);
    int n = point.size();
    vector<int> index1, index2;
    int k_1, k_2;
    length = 0;
    if ((tmp_max - tmp_min) <= n / 2)
    {
        k_1 = tmp_min;
        k_2 = tmp_max;
        get_length(point, k_1, k_2, length, xy);
    }
    else
    {
        for (int i = 0; i < tmp.size(); i++)
        {
            if (tmp[i] < point.size() / 2)
            {
                index1.push_back(tmp[i]);
            }
            if (tmp[i] > point.size() / 2)
            {
                index2.push_back(tmp[i]);
            }
        }
        k_1 = max_all(index1);
        k_2 = min_all(index2);
        get_length(point, k_2, k_1, length, xy);
    }
}

int dcmp(float x)
{
    const double eps = 1e-8;
    if (x > eps)
        return 1;
    return x < -eps ? -1 : 0;
}

struct MyPoint
{
    float x, y;
};

struct MyPoint3d
{
    float x, y, z;
};

bool check3d(MyPoint3d xyz)
{
    return (xyz.x == 0) && (xyz.y == 0) && (xyz.z == 0);
}

float cross(MyPoint a, MyPoint b, MyPoint c) /// 叉积
{
    return (a.x - c.x) * (b.y - c.y) - (b.x - c.x) * (a.y - c.y);
}

MyPoint intersection(MyPoint a, MyPoint b, MyPoint c, MyPoint d)
{
    MyPoint p = a;
    float t = ((a.x - c.x) * (c.y - d.y) - (a.y - c.y) * (c.x - d.x)) /
              ((a.x - b.x) * (c.y - d.y) - (a.y - b.y) * (c.x - d.x));
    p.x += (b.x - a.x) * t;
    p.y += (b.y - a.y) * t;
    return p;
}

// 计算多边形面积
float directedArea(MyPoint p[], int n)
{
    if (n < 3)
        return 0.0;
    float s = p[0].y * (p[n - 1].x - p[1].x);
    for (int i = 1; i < n - 1; ++i)
        s += p[i].y * (p[i - 1].x - p[i + 1].x);
    s += p[n - 1].y * (p[n - 2].x - p[0].x);
    return s * 0.5;
}

float PolygonArea(MyPoint p[], int n)
{
    return fabs(directedArea(p, n));
}

float CPIA(MyPoint a[], MyPoint b[], int na, int nb) // ConvexPolygonIntersectArea
{
    MyPoint p[20], tmp[20];
    int tn, sflag, eflag;
    a[na] = a[0], b[nb] = b[0];
    memcpy(p, b, sizeof(MyPoint) * (nb + 1));
    for (int i = 0; i < na && nb > 2; i++)
    {
        sflag = dcmp(cross(a[i + 1], p[0], a[i])); // 大于0同侧，小于0异侧
        for (int j = tn = 0; j < nb; j++, sflag = eflag)
        {
            if (sflag >= 0)
                tmp[tn++] = p[j];
            eflag = dcmp(cross(a[i + 1], p[j + 1], a[i]));
            if ((sflag ^ eflag) == -2)
                tmp[tn++] = intersection(a[i], a[i + 1], p[j], p[j + 1]); /// 求交点
        }
        memcpy(p, tmp, sizeof(MyPoint) * tn);
        nb = tn, p[nb] = p[0];
    }
    if (nb < 3)
        return 0.0;
    return PolygonArea(p, nb);
}

float SPIA(MyPoint a[], MyPoint b[], int na, int nb) /// SimplePolygonIntersectArea 调用此函数
{
    int i, j;
    MyPoint t1[4], t2[4];
    float res = 0, num1, num2;
    t1[0] = a[0], t2[0] = b[0];
    for (i = 2; i < na; i++)
    {
        t1[1] = a[i - 1], t1[2] = a[i];
        num1 = dcmp(cross(t1[1], t1[2], t1[0])); // 判断凹凸性（默认012为逆的情况）
        if (num1 < 0)
            swap(t1[1], t1[2]);
        for (j = 2; j < nb; j++)
        {
            t2[1] = b[j - 1], t2[2] = b[j];
            num2 = dcmp(cross(t2[1], t2[2], t2[0]));
            if (num2 < 0)
                swap(t2[1], t2[2]);
            res += CPIA(t1, t2, 3, 3) * num1 * num2;
        }
    }
    return res;
}

float Intersection_area(vector<Point2f> pp1, vector<Point2f> pp2)
{
    int n1 = pp1.size();
    int n2 = pp2.size();
    MyPoint *p1 = new MyPoint[n1];
    MyPoint *p2 = new MyPoint[n2];

    for (int i = 0; i < n1; i++)
    {
        (*(p1 + i)).x = pp1[i].x;
        (*(p1 + i)).y = pp1[i].y;
    }
    for (int i = 0; i < n2; i++)
    {
        (*(p2 + i)).x = pp2[i].x;
        (*(p2 + i)).y = pp2[i].y;
    }

    if (directedArea(p1, n1) < 0)
        reverse(p1, p1 + n1);
    if (directedArea(p2, n2) < 0)
        reverse(p2, p2 + n2);
    float area = SPIA(p1, p2, n1, n2);
    delete[] p1;
    delete[] p2;
    return area;
}

MyPoint3d calmat(float a0, float b0, float c0, float d0, float a1, float b1, float c1, float d1, float a2, float b2,
                 float c2, float d2)
{
    MyPoint3d xyz;
    float t, t1, t2;
    t = a0 / a1;
    a1 = a1 * t - a0;
    b1 = b1 * t - b0;
    c1 = c1 * t - c0;
    d1 = d1 * t - d0;

    t1 = a0 / a2;
    a2 = a2 * t1 - a0;
    b2 = b2 * t1 - b0;
    c2 = c2 * t1 - c0;
    d2 = d2 * t1 - d0;

    t2 = b1 / b2;
    a2 = a2 * t2 - a1;
    b2 = b2 * t2 - b1;
    c2 = c2 * t2 - c1;
    d2 = d2 * t2 - d1;

    xyz.z = d2 / c2;
    xyz.y = (d1 - c1 * xyz.z) / b1;
    xyz.x = (d0 - c0 * xyz.z - b0 * xyz.y) / a0;

    return xyz;
}

template <class T> MyPoint3d calc(T matrix[4][5])
{
    T base_D = matrix[1][1] * matrix[2][2] * matrix[3][3] + matrix[2][1] * matrix[3][2] * matrix[1][3] +
               matrix[3][1] * matrix[1][2] * matrix[2][3]; // 计算行列式
    base_D = base_D - (matrix[1][3] * matrix[2][2] * matrix[3][1] + matrix[1][1] * matrix[2][3] * matrix[3][2] +
                       matrix[1][2] * matrix[2][1] * matrix[3][3]);
    MyPoint3d xyz;
    if (base_D != 0)
    {
        T x_D = matrix[1][4] * matrix[2][2] * matrix[3][3] + matrix[2][4] * matrix[3][2] * matrix[1][3] +
                matrix[3][4] * matrix[1][2] * matrix[2][3];
        x_D = x_D - (matrix[1][3] * matrix[2][2] * matrix[3][4] + matrix[1][4] * matrix[2][3] * matrix[3][2] +
                     matrix[1][2] * matrix[2][4] * matrix[3][3]);
        T y_D = matrix[1][1] * matrix[2][4] * matrix[3][3] + matrix[2][1] * matrix[3][4] * matrix[1][3] +
                matrix[3][1] * matrix[1][4] * matrix[2][3];
        y_D = y_D - (matrix[1][3] * matrix[2][4] * matrix[3][1] + matrix[1][1] * matrix[2][3] * matrix[3][4] +
                     matrix[1][4] * matrix[2][1] * matrix[3][3]);
        T z_D = matrix[1][1] * matrix[2][2] * matrix[3][4] + matrix[2][1] * matrix[3][2] * matrix[1][4] +
                matrix[3][1] * matrix[1][2] * matrix[2][4];
        z_D = z_D - (matrix[1][4] * matrix[2][2] * matrix[3][1] + matrix[1][1] * matrix[2][4] * matrix[3][2] +
                     matrix[1][2] * matrix[2][1] * matrix[3][4]);

        T x = x_D / base_D;
        T y = y_D / base_D;
        T z = z_D / base_D;
        xyz.x = x;
        xyz.y = y;
        xyz.z = z;
    }
    else
    {
        // cout << "calc has troble!" << endl;
        gcode = WPP_ERR_MATCH_CAL_ERR;
        gerror = "match failed: calc.";
        zlog_error(this_zc, "calc has trouble, match failed.");
        // throw std::runtime_error(__func__);
        // exit(0);
        xyz.x = 0;
        xyz.y = 0;
        xyz.z = 0;
    }
    return xyz;
}

MyPoint3d getfrom3p(MyPoint3d xyz1, Point3f xyz2, MyPoint3d xyz2_5)
{

    float matrix[4][5]; // 三元一次方程组
    matrix[1][1] = ((xyz2.y - xyz1.y) * (xyz2_5.z - xyz1.z) - (xyz2.z - xyz1.z) * (xyz2_5.y - xyz1.y));

    matrix[1][2] = ((xyz2.z - xyz1.z) * (xyz2_5.x - xyz1.x) - (xyz2.x - xyz1.x) * (xyz2_5.z - xyz1.z));
    matrix[1][3] = ((xyz2.x - xyz1.x) * (xyz2_5.y - xyz1.y) - (xyz2.y - xyz1.y) * (xyz2_5.x - xyz1.x));
    matrix[1][4] = matrix[1][1] * xyz1.x + matrix[1][2] * xyz1.y + matrix[1][3] * xyz1.z;
    matrix[2][1] = xyz2.x - xyz1.x;
    matrix[2][2] = xyz2.y - xyz1.y;
    matrix[2][3] = xyz2.z - xyz1.z;
    matrix[2][4] = (xyz2.x - xyz1.x) * xyz2.x + (xyz2.y - xyz1.y) * xyz2.y + (xyz2.z - xyz1.z) * xyz2.z;
    matrix[3][1] = xyz2_5.x - xyz2.x;
    matrix[3][2] = xyz2_5.y - xyz2.y;
    matrix[3][3] = xyz2_5.z - xyz2.z;
    matrix[3][4] = (xyz2_5.x - xyz2.x) * xyz2_5.x + (xyz2_5.y - xyz2.y) * xyz2_5.y + (xyz2_5.z - xyz2.z) * xyz2_5.z;

    return calc<float>(matrix);
}
MyPoint3d getfrom3p2(MyPoint3d xyz1, Point3f xyz2, MyPoint3d xyz2_5)
{

    float a0 = ((xyz2.y - xyz1.y) * (xyz2_5.z - xyz1.z) - (xyz2.z - xyz1.z) * (xyz2_5.y - xyz1.y));
    float b0 = ((xyz2.z - xyz1.z) * (xyz2_5.x - xyz1.x) - (xyz2.x - xyz1.x) * (xyz2_5.z - xyz1.z));
    float c0 = ((xyz2.x - xyz1.x) * (xyz2_5.y - xyz1.y) - (xyz2.y - xyz1.y) * (xyz2_5.x - xyz1.x));
    float d0 = a0 * xyz1.x + b0 * xyz1.y + c0 * xyz1.z;
    float a1 = xyz2.x - xyz1.x;
    float b1 = xyz2.y - xyz1.y;
    float c1 = xyz2.z - xyz1.z;
    float d1 = (xyz2.x - xyz1.x) * xyz2.x + (xyz2.y - xyz1.y) * xyz2.y + (xyz2.z - xyz1.z) * xyz2.z;
    float a2 = xyz2_5.x - xyz2.x;
    float b2 = xyz2_5.y - xyz2.y;
    float c2 = xyz2_5.z - xyz2.z;
    float d2 = (xyz2_5.x - xyz2.x) * xyz2_5.x + (xyz2_5.y - xyz2.y) * xyz2_5.y + (xyz2_5.z - xyz2.z) * xyz2_5.z;

    return calmat(a0, b0, c0, d0, a1, b1, c1, d1, a2, b2, c2, d2);
}

MyPoint3d circle_fit3d(MyPoint3d xyz1, Point3f xyz2, Point3f xyz3, MyPoint3d xyz4)
{
    MyPoint3d xyz2_5, x1y1z1, x2y2z2, xyz;
    xyz2_5.x = (xyz2.x + xyz3.x) / 2;
    xyz2_5.y = (xyz2.y + xyz3.y) / 2;
    xyz2_5.z = (xyz2.z + xyz3.z) / 2;

    x1y1z1 = getfrom3p(xyz1, xyz2, xyz2_5);
    if (check3d(x1y1z1)) return x1y1z1;
    x2y2z2 = getfrom3p(xyz4, xyz3, xyz2_5);
    if (check3d(x2y2z2)) return x2y2z2;
    xyz.x = (x1y1z1.x + x2y2z2.x) / 2;
    xyz.y = (x1y1z1.y + x2y2z2.y) / 2;
    xyz.z = (x1y1z1.z + x2y2z2.z) / 2;

    return xyz;
}

struct MyPoint3
{
    float x, y;
    int ind;
};

float theta(float x, float y)
{
    if (x == 0)
    {
        if (y > 0)
            return M_PI / 2;
        if (y < 0)
            return -M_PI / 2;
        if (y == 0)
            return 0;
    }
    else if (x > 0)
        return atan(y / x);
    else
    {
        if (y >= 0)
            return M_PI + atan(y / x);
        if (y < 0)
            return -M_PI + atan(y / x);
    }
    return 0;
}

vector<int> fitting_by_circle(vector<Point3f> &point_list, MyPoint3d xyz, int hull_index2, int hull_index3,
                              bool point_clock_wise, Point3f parameter)
{
    int l = point_list.size();
    // if (parameter.x == 0 && parameter.y == 0) cout << "2d" << endl;
    // else cout << "3d" << endl;
    vector<int> point_list_index(l, 0);
    float a = parameter.x;
    float b = parameter.y;
    float c = parameter.z;
    float x0 = xyz.x;
    float y0 = xyz.y;
    float z0 = xyz.z;
    float x1 = point_list[hull_index2].x;
    float y1 = point_list[hull_index2].y;
    float z1 = point_list[hull_index2].z;
    float x2 = point_list[hull_index3].x;
    float y2 = point_list[hull_index3].y;
    float z2 = point_list[hull_index3].z;
    float r0 = sqrt(pow((x1 - x0), 2) + pow((y1 - y0), 2) + pow((z1 - z0), 2));
    float theta1 = asin((z1 - z0) / r0);
    float fhi1_1 = acos((x1 - x0) / r0 / cos(theta1));
    float fhi1_2 = asin((y1 - y0) / r0 / cos(theta1));
    float fhi1;
    float fhi;
    float theta;
    if (abs(fhi1_1 - fhi1_2) < 0.01)
    {
        fhi1 = fhi1_1;
    }
    else if (abs(fhi1_1 + fhi1_2 - M_PI) < 0.01)
    {
        fhi1 = fhi1_1;
    }
    else if (abs(fhi1_1 + fhi1_2) < 0.01)
    {
        fhi1 = fhi1_2 + 2 * M_PI;
    }
    else
    {
        fhi1 = 2 * M_PI - fhi1_1;
    }
    float theta2 = asin((z2 - z0) / r0);
    float fhi2_1 = acos((x2 - x0) / r0 / cos(theta2));
    float fhi2_2 = asin((y2 - y0) / r0 / cos(theta2));
    float fhi2;
    // cout << fhi2_1 << ' ' << fhi2_2 << endl;
    if (abs(fhi2_1 - fhi2_2) < 0.01)
    {
        fhi2 = fhi2_1;
    }
    else if (abs(fhi2_1 + fhi2_2 - M_PI) < 0.01)
    {
        fhi2 = fhi2_1;
    }
    else if (abs(fhi2_1 + fhi2_2) < 0.01)
    {
        fhi2 = fhi2_2 + 2 * M_PI;
    }
    else
    {
        fhi2 = 2 * M_PI - fhi2_1;
    }
    // cout << fhi1 << ' ' << fhi2 << endl;
    if (!point_clock_wise && fhi2 < fhi1)
    {
        fhi2 += 2 * M_PI;
    }
    else if (point_clock_wise && fhi2 > fhi1)
    {
        fhi1 += 2 * M_PI;
    }
    // cout << fhi1 << " " << fhi2 << endl;
    if (hull_index2 < hull_index3)
    {
        for (int i = hull_index2 + 1; i < hull_index3; i++)
        {
            fhi = fhi1 + (fhi2 - fhi1) / (hull_index3 - hull_index2) * (i - hull_index2);
            theta = atan(-(a * cos(fhi) + b * sin(fhi)) / c);
            point_list[i].x = x0 + r0 * cos(theta) * cos(fhi);
            point_list[i].y = y0 + r0 * cos(theta) * sin(fhi);
            point_list[i].z = z0 + r0 * sin(theta);
            point_list_index[i] = 1;
        }
    }
    else
    {
        for (int i = 0; i < hull_index3; i++)
        {
            fhi = fhi1 + (fhi2 - fhi1) / (l + hull_index3 - hull_index2) * (i + l - hull_index2);
            theta = atan(-(a * cos(fhi) + b * sin(fhi)) / c);
            point_list[i].x = x0 + r0 * cos(theta) * cos(fhi);
            point_list[i].y = y0 + r0 * cos(theta) * sin(fhi);
            point_list[i].z = z0 + r0 * sin(theta);
            point_list_index[i] = 1;
        }
        for (int i = hull_index2 + 1; i < l; i++)
        {
            fhi = fhi1 + (fhi2 - fhi1) / (l + hull_index3 - hull_index2) * (i - hull_index2);
            theta = atan(-(a * cos(fhi) + b * sin(fhi)) / c);
            point_list[i].x = x0 + r0 * cos(theta) * cos(fhi);
            point_list[i].y = y0 + r0 * cos(theta) * sin(fhi);
            point_list[i].z = z0 + r0 * sin(theta);
            point_list_index[i] = 1;
        }
    }

    return point_list_index;
}

vector<Point3f> change_2dto3d(vector<Point2f> point)
{
    vector<Point3f> point_3d;
    for (int s_i = 0; s_i < point.size(); s_i++)
    {
        point_3d.push_back(Point3f(point[s_i].x, point[s_i].y, 0));
    }
    return point_3d;
}

vector<Point2f> change_3dto2d(vector<Point3f> point_3d)
{
    vector<Point2f> point;
    for (int s_i = 0; s_i < point_3d.size(); s_i++)
    {
        point.push_back(Point2f(point_3d[s_i].x, point_3d[s_i].y));
    }
    return point;
}

vector<int> Complement_circle_3d(vector<Point2f> &point, vector<Point3f> &point3d, vector<Point2f> xy,
                                 vector<int> hull_index, bool point_clock_wise, Point3f parameter)
{
    // the index of point to the hull
    int l = hull_index.size();
    int len_p = point.size();
    int index1 = find(point.begin(), point.end(), xy.front()) - point.begin();
    int index2 = find(point.begin(), point.end(), xy.back()) - point.begin();
    int index1tohullindex1 = 0, index1tohullindex2 = 0;
    int i1_a = 0, i1_b = 0, i2 = 0, i3 = 0, i4_a = 0, i4_b = 0;
    // int maxh = max_all(hull_index);
    // int minh = min_all(hull_index);
    // float c_x, c_y, c_z;
    if (index1 >= hull_index.back() || index1 < hull_index.front())
    {
        index1tohullindex1 = l - 1;
    }
    else
    {
        for (int i = 0; i < l - 1; i++)
        {
            if (hull_index[i] <= index1 && hull_index[i + 1] > index1)
            {
                index1tohullindex1 = i;
                break;
            }
        }
    }
    if (hull_index.back() < index2 || hull_index.front() >= index2)
    {
        index1tohullindex2 = 0;
    }
    else
    {
        for (int i = 0; i < l - 1; i++)
        {
            if (hull_index[i] < index2 && hull_index[i + 1] >= index2)
            {
                index1tohullindex2 = i + 1;
                break;
            }
        }
    }
    for (int t_i = 0; t_i < l; t_i++)
    {
        int ihd = index1tohullindex1 - 1 - t_i;
        if (ihd < 0)
            ihd = ihd + l;

        float tmp_com = float(abs(hull_index[ihd] - hull_index[index1tohullindex1])) / point.size();
        if (tmp_com > 0.02 && tmp_com < 0.98)
        {
            i1_a = index1tohullindex1 - 2 - t_i;
            i1_b = ihd;
            i2 = index1tohullindex1 - t_i;
            if (i1_a < 0)
                i1_a = i1_a + l;
            if (i2 < 0)
                i2 = i2 + l;
            break;
        }
    }
    for (int t_i = 0; t_i < l; t_i++)
    {
        float tmp_com =
            float(abs(hull_index[(index1tohullindex2 + 1 + t_i) % l] - hull_index[index1tohullindex2 % l])) /
            point.size();
        if (tmp_com > 0.02 && tmp_com < 0.98)
        {
            i3 = (index1tohullindex2 + t_i) % l;
            i4_a = (index1tohullindex2 + 1 + t_i) % l;
            i4_b = (index1tohullindex2 + 2 + t_i) % l;
            break;
        }
    }

    /*
    i1_a = index1tohullindex1 - 2;
    i1_b = index1tohullindex1 - 1;
    i2 = index1tohullindex1;
    i3 = index1tohullindex2;
    i4_a = (index1tohullindex2 + 1) % l;
    i4_b = (index1tohullindex2 + 2) % l;

    if (i1_a < 0) i1_a = i1_a + l;
    if (i1_b < 0) i1_b = i1_b + l;
    */

    vector<Point3f> point_show = change_2dto3d(point);

    if ((hull_index[i3] - hull_index[i2] != 1) && ((hull_index[i2] != len_p - 1) || (hull_index[i3] != 0)))
    {

        MyPoint3d hull_1_show, hull_4_show;
        hull_1_show.x = (point_show[hull_index[i1_a]].x + point_show[hull_index[i1_b]].x) / 2;
        hull_1_show.y = (point_show[hull_index[i1_a]].y + point_show[hull_index[i1_b]].y) / 2;
        hull_1_show.z = (point_show[hull_index[i1_a]].z + point_show[hull_index[i1_b]].z) / 2;
        hull_4_show.x = (point_show[hull_index[i4_a]].x + point_show[hull_index[i4_b]].x) / 2;
        hull_4_show.y = (point_show[hull_index[i4_a]].y + point_show[hull_index[i4_b]].y) / 2;
        hull_4_show.z = (point_show[hull_index[i4_a]].z + point_show[hull_index[i4_b]].z) / 2;

        MyPoint3d xyz_show =
            circle_fit3d(hull_1_show, point_show[hull_index[i2]], point_show[hull_index[i3]], hull_4_show);

        fitting_by_circle(point_show, xyz_show, hull_index[i2], hull_index[i3], point_clock_wise,
                          Point3f(0, 0, parameter.z));

        point = change_3dto2d(point_show);

        MyPoint3d hull_1, hull_4;
        hull_1.x = (point3d[hull_index[i1_a]].x + point3d[hull_index[i1_b]].x) / 2;
        hull_1.y = (point3d[hull_index[i1_a]].y + point3d[hull_index[i1_b]].y) / 2;
        hull_1.z = (point3d[hull_index[i1_a]].z + point3d[hull_index[i1_b]].z) / 2;
        hull_4.x = (point3d[hull_index[i4_a]].x + point3d[hull_index[i4_b]].x) / 2;
        hull_4.y = (point3d[hull_index[i4_a]].y + point3d[hull_index[i4_b]].y) / 2;
        hull_4.z = (point3d[hull_index[i4_a]].z + point3d[hull_index[i4_b]].z) / 2;

        MyPoint3d xyz = circle_fit3d(hull_1, point3d[hull_index[i2]], point3d[hull_index[i3]], hull_4);
        return fitting_by_circle(point3d, xyz, hull_index[i2], hull_index[i3], point_clock_wise, parameter);
    }

    vector<int> point_list_index(len_p, 0);
    return point_list_index;
}

float *MatT(int row, int col, float *Mat) // 矩阵转化
{
    float *result = new float[row * col]; // 结果
    for (int i = 0; i < row * col; i++)
    {
        int x = i + 1; // i从0开始 x从1开始
        int rowMat = 1;
        int colMat = 0;
        while (1)
        {
            if (x - col > 0)
            {
                x = x - col;
                rowMat++;
            }
            else
            {
                colMat = x;
                break;
            }
        }
        result[(colMat - 1) * row + rowMat - 1] = Mat[i]; // 转化为一维坐标i=(colMat-1)*row+rowMat-1
    }
    return result;
}

float det(int n, float *Mat) // 求行列式
{
    if (n == 1)
        return Mat[0];
    float *subMat = new float[(n - 1) * (n - 1)];
    int mov = 0;
    double sum = 0.0;
    for (int i = 0; i < n; i++)
    {
        for (int k = 0; k < n - 1; k++)
        {
            mov = i > k ? 0 : 1;
            for (int j = 0; j < n - 1; j++)
            {
                subMat[k * (n - 1) + j] = Mat[(k + mov) * n + j + 1];
            }
        }
        int flag = (i % 2 == 0 ? 1 : -1);
        sum += flag * Mat[i * n] * det(n - 1, subMat);
    }
    delete[] subMat;
    return sum;
}

float *revers(float *Mat, int n)
{ // 进行求逆
    int i, j;
    float *subMat = new float[(n - 1) * (n - 1)];
    float *adjointMat = new float[n * n];
    float detMat;
    float *inverseMat = new float[n * n];
    detMat = det(n, Mat);
    int adjointMat_index = 0;
    for (int Mat_i = 1; Mat_i <= n; Mat_i++)
    {
        for (int Mat_j = 1; Mat_j <= n; Mat_j++)
        {
            int M_index = 0;            // 求mat  i，j的余子式Mij
            for (i = 0; i < n * n; i++) // 第x个元素对应n阶矩阵的第row行第col列
            {
                int x = i + 1;
                int row = 1;
                int col = 0;
                while (1)
                {
                    if (x - n > 0)
                    {
                        x = x - n;
                        row++;
                    }
                    else
                    {
                        col = x;
                        break;
                    }
                }
                if (row != Mat_i && col != Mat_j)
                {
                    subMat[M_index] = Mat[i];
                    M_index++;
                }
            }
            adjointMat[adjointMat_index] = ((Mat_i + Mat_j) % 2 == 0 ? 1 : -1) * det(n - 1, subMat);
            adjointMat_index++;
        }
    }
    adjointMat = MatT(n, n, adjointMat); // 求出伴随矩阵
    int adMat_index = 0;
    for (i = 0; i < n; i++)
    {
        for (j = 0; j < n; j++)
        {
            adMat_index++;
        }
    }
    for (i = 0; i < n * n; i++)
        inverseMat[i] = adjointMat[i] / detMat;
    delete[] Mat;
    return inverseMat;
}

void planefit(vector<Point3f> point3d_s, vector<Point3f> &parameters, float &a, float &b, float &c)
{
    vector<Point3f> A;
    vector<float> B;
    for (auto P : point3d_s)
    {
        A.push_back(Point3f(P.x, P.y, 1));
        B.push_back(P.z);
    }
    int n = A.size();
    float *AA = new float[n * 3];
    for (int i = 0; i < n; i++)
    {
        AA[i * 3] = A[i].x;
        AA[i * 3 + 1] = A[i].y;
        AA[i * 3 + 2] = A[i].z;
    }
    float *Mat = new float[3 * 3];
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            Mat[3 * i + j] = 0;
            for (int k = 0; k < n; k++)
            {
                Mat[3 * i + j] += AA[k * 3 + i] * AA[k * 3 + j];
            }
        }
    }
    float *reM = revers(Mat, 3);
    float *BB = new float[3 * n];
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < n; j++)
        {
            BB[i * n + j] = 0;
            for (int k = 0; k < 3; k++)
            {
                BB[i * n + j] += reM[3 * i + k] * AA[j * 3 + k];
            }
        }
    }
    a = 0;
    b = 0;
    c = 0;
    for (int i = 0; i < n; i++)
    {
        a += BB[i] * B[i];
        b += BB[n + i] * B[i];
        c += BB[2 * n + i] * B[i];
    }
    parameters.push_back(Point3f(a, b, -1));
}

vector<Point3f> pointsfit(vector<vector<Point3f>> &point3d)
{
    vector<Point3f> parameters;
    float a, b, c;
    for (int i = 0; i < point3d.size(); i++)
    {
        planefit(point3d[i], parameters, a, b, c);
        for (int j = 0; j < point3d[i].size(); j++)
        {
            point3d[i][j].z = a * point3d[i][j].x + b * point3d[i][j].y + c;
        }
    }
    return parameters;
}

template <class T> void cal_mean(vector<vector<T>> points, vector<float> &point_mean)
{
    point_mean.clear();
    float mean_x;
    float mean_y;
    int np = points.size();
    for (int ii = 0; ii < np; ii++)
    {
        mean_x = 0;
        mean_y = 0;
        int n_ij = points[ii].size();
        for (int jj = 0; jj < n_ij; jj++)
        {
            mean_x += points[ii][jj].x;
            mean_y += points[ii][jj].y;
        }
        mean_x /= n_ij;
        mean_y /= n_ij;
        point_mean.push_back(mean_x);
        point_mean.push_back(mean_y);
    }
}

vector<vector<Point2f>> change_point(vector<vector<Point3f>> point3d, vector<float> point3d_mean,
                                     vector<float> point_mean, vector<float> point_xy, vector<float> point3d_xy)
{
    vector<vector<Point2f>> point_show;
    vector<Point2f> point_show_single;
    int np = point3d.size();
    float x, y;
    for (int s_i = 0; s_i < np; s_i++)
    {
        point_show_single.clear();
        int nj = point3d[s_i].size();
        for (int j = 0; j < nj; j++)
        {
            x = (point3d[s_i][j].x - point3d_mean[2 * s_i]) * (point_xy[4 * s_i + 1] - point_xy[4 * s_i]) /
                    (point3d_xy[4 * s_i + 1] - point3d_xy[4 * s_i]) +
                point_mean[2 * s_i];
            y = (point3d[s_i][j].y - point3d_mean[2 * s_i + 1]) * (point_xy[4 * s_i + 3] - point_xy[4 * s_i + 2]) /
                    (point3d_xy[4 * s_i + 3] - point3d_xy[4 * s_i + 2]) +
                point_mean[2 * s_i + 1];
            point_show_single.push_back(Point2f(x, y));
        }
        point_show.push_back(point_show_single);
    }
    return point_show;
}

vector<WOOD> getsinglecover(vector<WOOD> input)
{
    vector<vector<Point2f>> points, point_show;
    vector<vector<Point3f>> point3d;
    vector<WOOD> output = input;

    for (auto i : input)
    {
        points.emplace_back(i.wood_points_uv);
        point3d.emplace_back(i.wood_points_3d);
    }

    int thre1 = 20;
    // int thre2 = 30;
    int thre_l = 20;
    int np;
    int zer = 0;
    float ri, rj;
    vector<float> pk, pj;
    vector<int> tmp1, tmp2;
    vector<Point2f> point, point1, point2;
    vector<Point3f> point3d1, point3d2;
    vector<Point2f> hull_list1, hull_list2;
    vector<int> hull_index1, hull_index2;
    bool point_clock_wise1, point_clock_wise2;
    float length1, length2;
    vector<Point2f> xy1, xy2;
    float length1_theta, length2_theta;
    float inter_area_i, inter_area_j;
    float max_x, min_x, max_y, min_y;
    float tmp_ij;
    vector<Point3f> parameters;
    // size_t n_ii;
    clock_t start, end;
    vector<float> point_xy, point3d_xy, point_mean, point3d_mean;
    vector<Point2f> point_list_by_circle;
    Mat pic, img, img_single_wood_adjusted;
    size_t n_ij;
    int p_k_l, p_j_l, pk_l, pj_l;
    float l1;
    // int cover_f1, cover_f2;
    double tm = 0;
    parameters = pointsfit(point3d);
    np = points.size();
    start = clock();
    for (int ii = 0; ii < np; ii++)
    {
        point = points[ii];
        max_x = point[zer].x;
        min_x = max_x;
        max_y = point[zer].y;
        min_y = max_y;
        n_ij = point.size();
        for (int jj = 0; jj < n_ij; jj++)
        {
            tmp_ij = point[jj].x;
            if (tmp_ij > max_x)
            {
                max_x = tmp_ij;
            }
            else if (tmp_ij < min_x)
            {
                min_x = tmp_ij;
            }
            tmp_ij = point[jj].y;
            if (tmp_ij > max_y)
            {
                max_y = tmp_ij;
            }
            else if (tmp_ij < min_y)
            {
                min_y = tmp_ij;
            }
        }
        point_xy.push_back(min_x);
        point_xy.push_back(max_x);
        point_xy.push_back(min_y);
        point_xy.push_back(max_y);
    }
    point3d_xy.clear();
    for (int ii = 0; ii < np; ii++)
    {
        max_x = point3d[ii][zer].x;
        min_x = max_x;
        max_y = point3d[ii][zer].y;
        min_y = max_y;
        n_ij = point3d[ii].size();
        for (int jj = 0; jj < n_ij; jj++)
        {
            tmp_ij = point3d[ii][jj].x;
            if (tmp_ij > max_x)
            {
                max_x = tmp_ij;
            }
            else if (tmp_ij < min_x)
            {
                min_x = tmp_ij;
            }
            tmp_ij = point3d[ii][jj].y;
            if (tmp_ij > max_y)
            {
                max_y = tmp_ij;
            }
            else if (tmp_ij < min_y)
            {
                min_y = tmp_ij;
            }
        }
        point3d_xy.push_back(min_x);
        point3d_xy.push_back(max_x);
        point3d_xy.push_back(min_y);
        point3d_xy.push_back(max_y);
    }

    //****************测试用(1/2)******************
    /*cal_mean(points, point_mean);
    cal_mean(point3d, point3d_mean);*/

    //****************************************

    for (int ii = 0; ii < np; ii++)
    {
        point1 = points[ii];
        point3d1 = point3d[ii];
        vector<int> point_list_index1(point1.size(), 0);
        cout << ii << endl;
        if (ii == 566) continue;
        for (int jj = ii + 1; jj < np; jj++)
        {
            point2 = points[jj];
            point3d2 = point3d[jj];
            vector<int> point_list_index2(point2.size(), 0);
            if (point_xy[4 * ii + 1] >= point_xy[4 * jj] && point_xy[4 * ii] <= point_xy[4 * jj + 1] &&
                point_xy[4 * ii + 3] >= point_xy[4 * jj + 2] && point_xy[4 * ii + 2] <= point_xy[4 * jj + 3])
            {
                p_k_l = point1.size();
                for (int k = 0; k < p_k_l; k++)
                {
                    if (point1[k].x <= point_xy[4 * jj + 1] + thre_l / 2 &&
                        point1[k].x >= point_xy[4 * jj] - thre_l / 2 &&
                        point1[k].y <= point_xy[4 * jj + 3] + thre_l / 2 &&
                        point1[k].y >= point_xy[4 * jj + 2] - thre_l / 2)
                    {
                        pk.push_back(point1[k].x);
                        pk.push_back(point1[k].y);
                        pk.push_back(k);
                    }
                }
                p_j_l = point2.size();
                for (int k = 0; k < p_j_l; k++)
                {
                    if (point2[k].x <= point_xy[4 * ii + 1] + thre_l / 2 &&
                        point2[k].x >= point_xy[4 * ii] - thre_l / 2 &&
                        point2[k].y <= point_xy[4 * ii + 3] + thre_l / 2 &&
                        point2[k].y >= point_xy[4 * ii + 2] - thre_l / 2)
                    {
                        pj.push_back(point2[k].x);
                        pj.push_back(point2[k].y);
                        pj.push_back(k);
                    }
                }

                pk_l = pk.size() / 3;
                pj_l = pj.size() / 3;
                for (int k = 0; k < pk_l; k++)
                {
                    for (int t = 0; t < pj_l; t++)
                    {
                        l1 = get_length_single2(pk[3 * k], pk[3 * k + 1], pj[3 * t], pj[3 * t + 1]);
                        if (l1 <= thre_l)
                        {
                            tmp1.push_back((int)pk[3 * k + 2]);
                            tmp2.push_back((int)pj[3 * t + 2]);
                        }
                    }
                }
                pk.clear();
                pj.clear();
            }
            else
            {
                continue;
            }
            std::sort(tmp1.begin(), tmp1.end());
            tmp1.erase(unique(tmp1.begin(), tmp1.end()), tmp1.end());
            std::sort(tmp2.begin(), tmp2.end());
            tmp2.erase(unique(tmp2.begin(), tmp2.end()), tmp2.end());

            inter_area_i = 0;
            for (auto tp1 : tmp1)
            {
                inter_area_i += point3d1[tp1].z;
            }
            inter_area_i /= tmp1.size();
            inter_area_j = 0;
            for (auto tp2 : tmp2)
            {
                inter_area_j += point3d2[tp2].z;
            }
            inter_area_j /= tmp2.size();

            if (tmp1.size() >= 2 && tmp2.size() >= 2)
            {

                conva(point1, hull_index1, point_clock_wise1);
                conva(point2, hull_index2, point_clock_wise2);

                ri = (point_xy[4 * ii + 1] - point_xy[4 * ii] + point_xy[4 * ii + 3] - point_xy[4 * ii + 2]) / 2;
                rj = (point_xy[4 * jj + 1] - point_xy[4 * jj] + point_xy[4 * jj + 3] - point_xy[4 * jj + 2]) / 2;
                seek_st_and_ed(tmp1, point1, length1, xy1);
                seek_st_and_ed(tmp2, point2, length2, xy2);
                length1_theta = length1 / ri / M_PI * 180;
                length2_theta = length2 / rj / M_PI * 180;
                if (length1_theta > thre1 || length2_theta > thre1)
                {

                    if (inter_area_i <= inter_area_j)
                    {

                        // cover_f1 = ii;
                        // cover_f2 = jj;
                        // cout << cover_f1 << "-" << cover_f2<<endl;
                        if (xy2.size() != 0)
                        {
                            point_list_index2 = Complement_circle_3d(point2, point3d2, xy2, hull_index2,
                                                                     point_clock_wise2, parameters[jj]);
                            point3d[jj] = point3d2;
                            points[jj] = point2;
                        }
                    }
                    else if (inter_area_i > inter_area_j)
                    {

                        // cover_f1 = jj;
                        // cover_f2 = ii;
                        // cout << cover_f1 << "-" << cover_f2 << endl;
                        if (xy1.size() != 0)
                        {
                            point_list_index1 = Complement_circle_3d(point1, point3d1, xy1, hull_index1,
                                                                     point_clock_wise1, parameters[ii]);
                            point3d[ii] = point3d1;
                            points[ii] = point1;
                        }
                    }
                }
                hull_index1.clear();
                hull_index2.clear();
            }
            tmp1.clear();
            tmp2.clear();
            xy1.clear();
            xy2.clear();
        }
    }
    end = clock(); // 结束时间
    tm += double(end - start) / CLOCKS_PER_SEC;

    //****************测试用(2/2)******************
    /*point_show = change_point(point3d, point3d_mean, point_mean, point_xy, point3d_xy);*/

    //****************************************
    point_show = points;

    for (int i = 0; i < output.size(); i++)
    {
        output[i].wood_points_uv = point_show[i];
        output[i].wood_points_3d = point3d[i];
    }
    return output;
}

vector<vector<WOOD>> getallcover(vector<vector<WOOD>> input)
{
    for (int i = 0; i < input.size(); i++)
    {
        input[i] = getsinglecover(input[i]);
    }
    return input;
}

#endif
