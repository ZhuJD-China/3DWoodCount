#pragma once
#ifndef __CROSS_PTS_H__
#define __CROSS_PTS_H__

#include <opencv2/opencv.hpp>
#include <opencv2/imgproc/types_c.h>
#include <iostream>
#include<algorithm>
#include<cmath>


#define M_PI 3.14159265358979323846

using namespace cv;
using namespace std;


Point cross_1_1(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.x - pt_border.x) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int right_pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x + 1);
		if (right_pixel == 0) {
			return middle;
		}
		else {
			return cross_1_1(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_1_1(center, middle, canvas_add_border);
	}
}


Point cross_1_2(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.y - pt_border.y) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int up_pixel = (int)canvas_add_border.at<uchar>(middle.y - 1, middle.x);
		if (up_pixel == 0) {
			return middle;
		}
		else {
			return cross_1_2(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_1_2(center, middle, canvas_add_border);
	}
}


Point cross_2_1(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.y - pt_border.y) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int up_pixel = (int)canvas_add_border.at<uchar>(middle.y - 1, middle.x);
		if (up_pixel == 0) {
			return middle;
		}
		else {
			return cross_2_1(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_2_1(center, middle, canvas_add_border);
	}
}


Point cross_2_2(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.x - pt_border.x) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int left_pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x - 1);
		if (left_pixel == 0) {
			return middle;
		}
		else {
			return cross_2_2(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_2_2(center, middle, canvas_add_border);
	}
}


Point cross_3_1(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.x - pt_border.x) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int left_pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x - 1);
		if (left_pixel == 0) {
			return middle;
		}
		else {
			return cross_3_1(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_3_1(center, middle, canvas_add_border);
	}
}


Point cross_3_2(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.y - pt_border.y) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int down_pixel = (int)canvas_add_border.at<uchar>(middle.y + 1, middle.x);
		if (down_pixel == 0) {
			return middle;
		}
		else {
			return cross_3_2(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_3_2(center, middle, canvas_add_border);
	}
}


Point cross_4_1(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.y - pt_border.y) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int down_pixel = (int)canvas_add_border.at<uchar>(middle.y + 1, middle.x);
		if (down_pixel == 0) {
			return middle;
		}
		else {
			return cross_4_1(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_4_1(center, middle, canvas_add_border);
	}
}

Point cross_4_2(Point center, Point pt_border, Mat canvas_add_border) {
	Point middle;
	middle.x = (int)((center.x + pt_border.x) / 2);
	middle.y = (int)((center.y + pt_border.y) / 2);
	if (abs(center.x - pt_border.x) < 2) {
		return middle;
	}
	int pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x);
	if (pixel == 255) {
		int right_pixel = (int)canvas_add_border.at<uchar>(middle.y, middle.x + 1);
		if (right_pixel == 0) {
			return middle;
		}
		else {
			return cross_4_2(middle, pt_border, canvas_add_border);
		}
	}
	else {
		return cross_4_2(center, middle, canvas_add_border);
	}
}


vector<vector<Point>> generate_points(Mat canvas_add_border, Point center, int left_add, int top_add) {
	vector<vector<Point>> cross_pts;
	vector<Point> cross_lowers;
	vector<Point> cross_uppers;
	for (int i = 0; i < 180; i++) {
		//cout << i << endl;
		if (i < 45) {
			float angle = i * M_PI / 180;
			float slope = tan(angle);
			int lower_x = 0;
			int lower_y = center.y + (int)(slope * center.x);
			int upper_x = canvas_add_border.cols - 1;
			int upper_y = center.y - (int)(slope * (canvas_add_border.cols - 1 - center.x));
			Point pt_border_lower = Point(lower_x, lower_y);
			Point pt_border_upper = Point(upper_x, upper_y);
			Point cross_lower = cross_3_1(center, pt_border_lower, canvas_add_border);
			Point cross_upper = cross_1_1(center, pt_border_upper, canvas_add_border);
			cross_lower.x -= left_add;
			cross_lower.y -= top_add;
			cross_upper.x -= left_add;
			cross_upper.y -= top_add;
			cross_lowers.push_back(cross_lower);
			cross_uppers.push_back(cross_upper);
			//cout << cross_upper << endl;
		}
		else if (i < 90) {
			float angle = (90 - i) * M_PI / 180;
			float slope = tan(angle);
			int lower_x = center.x - (int)(slope * (canvas_add_border.rows - 1 - center.y));
			int lower_y = canvas_add_border.rows - 1;
			int upper_x = center.x + (int)(slope * center.y);
			int upper_y = 0;
			Point pt_border_lower = Point(lower_x, lower_y);
			Point pt_border_upper = Point(upper_x, upper_y);
			Point cross_lower = cross_3_2(center, pt_border_lower, canvas_add_border);
			Point cross_upper = cross_1_2(center, pt_border_upper, canvas_add_border);
			cross_lower.x -= left_add;
			cross_lower.y -= top_add;
			cross_upper.x -= left_add;
			cross_upper.y -= top_add;
			cross_lowers.push_back(cross_lower);
			cross_uppers.push_back(cross_upper);
			//cout << cross_upper << endl;
		}
		else if (i < 135) {
			float angle = (i - 90) * M_PI / 180;
			float slope = tan(angle);
			int lower_x = center.x + (int)(slope * (canvas_add_border.rows - 1 - center.y));
			int lower_y = canvas_add_border.rows - 1;
			int upper_x = center.x - (int)(slope * center.y);
			int upper_y = 0;
			Point pt_border_lower = Point(lower_x, lower_y);
			Point pt_border_upper = Point(upper_x, upper_y);
			Point cross_lower = cross_4_1(center, pt_border_lower, canvas_add_border);
			Point cross_upper = cross_2_1(center, pt_border_upper, canvas_add_border);
			cross_lower.x -= left_add;
			cross_lower.y -= top_add;
			cross_upper.x -= left_add;
			cross_upper.y -= top_add;
			cross_lowers.push_back(cross_lower);
			cross_uppers.push_back(cross_upper);
			//cout << cross_upper << endl;
		}
		else {
			float angle = (180 - i) * M_PI / 180;
			float slope = tan(angle);
			int lower_x = canvas_add_border.cols - 1;
			int lower_y = center.y + (int)(slope * (canvas_add_border.cols - 1 - center.x));
			int upper_x = 0;
			int upper_y = center.y - (int)(slope * center.x);
			Point pt_border_lower = Point(lower_x, lower_y);
			Point pt_border_upper = Point(upper_x, upper_y);
			Point cross_lower = cross_4_2(center, pt_border_lower, canvas_add_border);
			Point cross_upper = cross_2_2(center, pt_border_upper, canvas_add_border);
			//cout << "cross_lower" << cross_lower << endl;
			//cout << "cross_upper" << cross_upper << endl;
			cross_lower.x -= left_add;
			cross_lower.y -= top_add;
			cross_upper.x -= left_add;
			cross_upper.y -= top_add;
			cross_lowers.push_back(cross_lower);
			cross_uppers.push_back(cross_upper);
			//cout << cross_upper << endl;
		}
	}
	cross_pts.push_back(cross_lowers);
	cross_pts.push_back(cross_uppers);
	return cross_pts;
}


#endif