#pragma once
#include <string>
#include <vector>

//-- 对一组图片进行校准
void rectify_(std::string datasetDir, std::string subDir, int width, int height,
        std::vector<std::string> &imgNames, int nThreads, std::string calibFileDir="./");

//-- 对一组图片进行处理，生成点云并计算组内、组间位姿；运行前需要先运行python脚本或者调用pyProcessGroup
void processGroup_(std::string datasetDir, std::string prevSubDir, std::string subDir,
        std::vector<std::string> &imgNames, int width, int height, int dw, int dh, float minD, float maxD,
        int nMinMatch, int nMinFit, int nThreads, int drawInliers = 0, std::string calibFileDir="./", int debugOutput = 0);

//-- 对整个数据集融合，生成融合后的点云、图片、轮廓
void merge_(std::string datasetDir, std::vector<std::string> subDirs, std::vector<std::string> &imgNames,
        int width, int height, int dw, int dh, int nThreads, std::vector<WOOD> &woods,
        std::string calibFileDir="./", int debugOutput = 0);
