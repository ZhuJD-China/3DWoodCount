#include "sys/stat.h"
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include "wpp_def.h"

using namespace std;

float gCalibThresh = 0.005;
extern int gDebug;


static inline bool exists1(string filename)
{
    struct stat buffer;
    return (stat(filename.c_str(), &buffer) == 0);
}

int wpp_calib_verify(string calibFileName, cv::Mat &imgL, cv::Mat &imgR,
        float &mean_err, float &max_err, float thresh_err,
        const int chessW = 22,
        const int chessH = 17,
        const float squreSize = 0.04)
{
    if (!(imgL.cols == imgR.cols && imgL.rows == imgR.rows && imgL.cols != 0 && imgL.rows != 0)) {
        zlog_error(this_zc, "Calib images error");
        gcode = WPP_ERR_BAD_CALIB_IMAGE;
        gerror = "Calib images error";
        return gcode;
    }

    if (!exists1(calibFileName)) {
        zlog_error(this_zc, "NO calib file %s", calibFileName.c_str());
        gcode = WPP_ERR_NO_CALIB_FILE;
        gerror = "No calib file";
        return gcode;
    }

    cv::Size2d chessBoardSize(chessW, chessH);

    //-- get calib params
    cv::Mat camK, camD, cam2K, cam2D;
    cv::Mat R1, R2, P1, P2, Q;
    cv::Mat R21, T21;
    {
        cv::FileStorage fs(calibFileName, cv::FileStorage::READ);

        fs["camK"] >> camK;
        fs["camD"] >> camD;
        fs["cam2K"] >> cam2K;
        fs["cam2D"] >> cam2D;
        fs["R21"] >> R21;
        fs["T21"] >> T21;

        fs["R1"] >> R1;
        fs["R2"] >> R2;
        fs["P1"] >> P1;
        fs["P2"] >> P2;
        fs.release();
    }

    cv::Mat map1L, map1R, map2L, map2R;
    cv::initUndistortRectifyMap(camK, camD, R1, P1, imgL.size(), CV_32FC1, map1L, map2L);
    cv::initUndistortRectifyMap(cam2K, cam2D, R2, P2, imgL.size(), CV_32FC1, map1R, map2R);

    cv::Mat rl, rr;
    cv::remap(imgL, rl, map1L, map2L, cv::INTER_LINEAR);
    cv::remap(imgR, rr, map1R, map2R, cv::INTER_LINEAR);

    int squaresX = chessBoardSize.width + 1;
    int squaresY = chessBoardSize.height + 1;
    float squareLength = 0.04f;
    float markerLength = 0.02f;
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    cv::aruco::CharucoBoard board(cv::Size(squaresX, squaresY), squareLength, markerLength, dictionary);
    cv::aruco::CharucoDetector detector(board);
    // cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    // cv::Ptr<cv::aruco::CharucoBoard> board = cv::aruco::CharucoBoard::create(squaresX, squaresY, squareLength, markerLength, dictionary);
    // cv::Ptr<cv::aruco::DetectorParameters> params = cv::aruco::DetectorParameters::create();

    auto processImg = [&detector](cv::Mat &img,
            vector<int> &charucoIds, vector<cv::Point2f> &charucoCorners)
    {
        // vector<int> markerIds;
        // vector<vector<cv::Point2f>> markerCorners;

        detector.detectBoard(img, charucoCorners, charucoIds);
        // cv::aruco::detectMarkers(img, board->dictionary, markerCorners, markerIds, params);
        // if (markerCorners.size() > 0)
        //     cv::aruco::interpolateCornersCharuco(markerCorners, markerIds, img, board, charucoCorners, charucoIds);

        if (charucoIds.size() > 0)
        {
            cv::Mat result = img.clone();
            cv::aruco::drawDetectedCornersCharuco(result, charucoCorners, charucoIds, cv::Scalar(255, 0, 0));
            return true;
        }
        return false;
    };

    vector<int> charucoIdsL, charucoIdsR;
    vector<cv::Point2f> charucoCornersL, charucoCornersR;

    if (processImg(rl, charucoIdsL, charucoCornersL) && processImg(rr, charucoIdsR, charucoCornersR))
    {
        vector<int> ids;
        vector<cv::Point2f> corners2f;
        vector<Eigen::Vector3f> points3f;

        auto calc3dPos = [&P1, &P2](cv::Point2f lPt, cv::Point2f rPt)
        {
            double dispBase = P2.at<double>(0, 2) - P1.at<double>(0, 2);
            double d = lPt.x - rPt.x + dispBase;
            double bf = -P2.at<double>(0, 3);
            double fx = P2.at<double>(0, 0);
            double fy = P2.at<double>(1, 1);
            double cx = P2.at<double>(0, 2);
            double cy = P2.at<double>(1, 2);

            double z = bf / d;
            double x = lPt.x;
            x = (x - cx) * z / fx;
            double y = lPt.y;
            y = (y - cy) * z / fy;
            return Eigen::Vector3f(x, y, z);
        };

        double maxVShift = 0;
        double sumVShift = 0;
        for (int i = 0; i < charucoIdsL.size(); i++)
        {
            for (int j = 0; j < charucoIdsR.size(); j++)
            {
                if (charucoIdsL[i] == charucoIdsR[j])
                {
                    ids.push_back(charucoIdsL[i]);
                    corners2f.push_back(charucoCornersL[i]);
                    points3f.push_back(calc3dPos(charucoCornersL[i], charucoCornersR[j]));

                    float s = abs(charucoCornersL[i].y - charucoCornersR[j].y);
                    if (s > maxVShift)
                        maxVShift = s;
                    sumVShift += s;
                }
            }
        }

        vector<int> cornerPtsId;
        vector<cv::Point2f> cornerPts2f;
        vector<Eigen::Vector3f> cornerPts3f;
        if (ids.size() >= 4)
        {
            for (int i = 0; i < 4; i++)
            {
                cornerPtsId.push_back(ids[0]);
                cornerPts2f.push_back(corners2f[0]);
                cornerPts3f.push_back(points3f[0]);
            }
            for (int i = 1; i < ids.size(); i++)
            {
                float score = cornerPts2f[0].x * cornerPts2f[0].x + cornerPts2f[0].y * cornerPts2f[0].y;
                if (corners2f[i].x * corners2f[i].x + corners2f[i].y * corners2f[i].y < score)
                {
                    cornerPts2f[0] = corners2f[i];
                    cornerPts3f[0] = points3f[i];
                    cornerPtsId[0] = ids[i];
                }
                score = cornerPts2f[1].x * cornerPts2f[1].x - cornerPts2f[1].y * cornerPts2f[1].y;
                if (corners2f[i].x * corners2f[i].x - corners2f[i].y * corners2f[i].y > score)
                {
                    cornerPts2f[1] = corners2f[i];
                    cornerPts3f[1] = points3f[i];
                    cornerPtsId[1] = ids[i];
                }
                score = cornerPts2f[2].x * cornerPts2f[2].x + cornerPts2f[2].y * cornerPts2f[2].y;
                if (corners2f[i].x * corners2f[i].x + corners2f[i].y * corners2f[i].y > score)
                {
                    cornerPts2f[2] = corners2f[i];
                    cornerPts3f[2] = points3f[i];
                    cornerPtsId[2] = ids[i];
                }
                score = -cornerPts2f[3].x * cornerPts2f[3].x + cornerPts2f[3].y * cornerPts2f[3].y;
                if (-corners2f[i].x * corners2f[i].x + corners2f[i].y * corners2f[i].y > score)
                {
                    cornerPts2f[3] = corners2f[i];
                    cornerPts3f[3] = points3f[i];
                    cornerPtsId[3] = ids[i];
                }
            }

            //-- obj points
            vector<Eigen::Vector3f> chessBoardPoints;
            for (int i = 0; i < chessBoardSize.height; i++)
            {
                for (int j = 0; j < chessBoardSize.width; j++)
                {
                    chessBoardPoints.push_back(Eigen::Vector3f(j * squreSize, i * squreSize, 0));
                }
            }

            vector<double> dists;
            vector<double> distsGt;
            for (int i = 0; i < cornerPts3f.size(); i++)
                for (int j = i + 1; j < cornerPts3f.size(); j++)
                    dists.push_back((cornerPts3f[i] - cornerPts3f[j]).norm());
            for (int i = 0; i < cornerPtsId.size(); i++)
                for (int j = i + 1; j < cornerPtsId.size(); j++)
                    distsGt.push_back((chessBoardPoints[cornerPtsId[i]] - chessBoardPoints[cornerPtsId[j]]).norm());
            double maxErr = 0;
            double sumErr = 0, sumGt = 0;
            for (int i = 0; i < dists.size(); i++)
            {
                double err = abs(dists[i] - distsGt[i]);
                printf("[%d]: estimated: %4f, gt: %4f, err: %4f, err/gt: %4f\n", i, dists[i], distsGt[i], err, err / distsGt[i]);
                sumGt += distsGt[i];
                sumErr += err;
                if (err / distsGt[i] > maxErr)
                    maxErr = err / distsGt[i];
            }
            printf("mean err/gt: %4f%%, max err/gt: %4f%%\n", sumErr / sumGt * 100, maxErr * 100);
            printf("mean vertical offset: %4f, max vertical offset: %4f\n", sumVShift / ids.size(), maxVShift);
            mean_err = sumErr / sumGt;
            max_err = maxErr;

            //-- store log
            {
                string resFile = calibFileName + ".accuracy_evaluation.yaml";
                cv::FileStorage fs(resFile, cv::FileStorage::WRITE);

                fs << "mean_err_percentage" << sumErr / sumGt * 100;
                fs << "max_err_percentage" << maxErr * 100;
                fs << "mean_vertical_offset" << sumVShift / ids.size();
                fs << "max_vertical_offset" << maxVShift;
                fs.release();
            }
            if (mean_err > thresh_err) {
                zlog_error(this_zc, "Calib result didn't pass");
                gcode = WPP_ERR_CALIB_RESULT;
                gerror = "Calib result didn't pass";
                return gcode;
            }
            return 0;
        }
        else {
            zlog_error(this_zc, "ids size Zeror");
            gcode = WPP_ERR_CALIB_API;
            gerror = "ids size Zeror";
            return gcode;
        }
    }
    else {
        zlog_error(this_zc, "processImg error");
        gcode = WPP_ERR_CALIB_API;
        gerror = "processImg error";
        return gcode;
    }
}

int wpp_calib_mono(vector<int> nDataset, vector<string> datasetDir,
        const int camIndex, const int width, const int height,
        const int chessW, const int chessH, const float squreSize, const string cfName)
{
    cv::Size imgSize = cv::Size(width, height);
    cv::Size2d chessBoardSize(chessW, chessH);
    int showImg = gDebug;

    vector<cv::Point3f> chessBoardPoints;
    for (int i = 0; i < chessBoardSize.height; i++)
    {
        for (int j = 0; j < chessBoardSize.width; j++)
        {
            chessBoardPoints.push_back(cv::Point3f(j * squreSize, i * squreSize, 0));
        }
    }

    vector<cv::Mat> imgs;
    //-- load imgs
    for (int ni = 0; ni < nDataset.size(); ni++) {
        for (int i = 0; i < nDataset[ni]; i++)
        {
            // printf(("loading image" + datasetDir[ni] + to_string(i) + ".jpg\n").c_str());
            string imgName = datasetDir[ni] + "/" + to_string(i) + ".jpg";
            cv::Mat tmp = cv::imread(imgName);
            if (tmp.empty()) {
                zlog_error(this_zc, "Cannot load image %s", imgName.c_str());
                gcode = WPP_ERR_NO_CALIB_IMAGE;
                gerror = imgName;
                return gcode;
            }
            // cv::rotate(tmp, tmp, cv::ROTATE_90_COUNTERCLOCKWISE);
            imgs.push_back(tmp);
        }
        zlog_debug(this_zc, "loaded %d images", nDataset[ni]);
    }

    int squaresX = chessBoardSize.width + 1;
    int squaresY = chessBoardSize.height + 1;
    float squareLength = 0.04f;
    float markerLength = 0.02f;
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    cv::aruco::CharucoBoard board(cv::Size(squaresX, squaresY), squareLength, markerLength, dictionary);
    cv::aruco::CharucoDetector detector(board);
    // cv::Ptr<cv::aruco::Dictionary> dictionary =
    //     cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    // cv::Ptr<cv::aruco::CharucoBoard> board =
    //     cv::aruco::CharucoBoard::create(squaresX, squaresY, squareLength, markerLength, dictionary);
    // cv::Ptr<cv::aruco::DetectorParameters> params =
    //     cv::aruco::DetectorParameters::create();
    vector<int> markerIds;

    //-- detect
    auto detectCharuco = [&detector, &chessBoardPoints, &showImg]
        (vector<cv::Mat> &imgs, vector<vector<cv::Point3f>> &objPtsCollect,
         vector<vector<cv::Point2f>> &cornersCollect, vector<vector<int>> &idsCollect)
        {
            objPtsCollect.clear();
            cornersCollect.clear();

            for (int i = 0; i < imgs.size(); i++)
            {
                // printf("processing [%d / %d]\n", i + 1, imgs.size());
                // vector<int> markerIds;
                // vector<vector<cv::Point2f>> markerCorners;
                vector<cv::Point2f> charucoCorners;
                vector<int> charucoIds;
                detector.detectBoard(imgs[i], charucoCorners, charucoIds);
                // cv::aruco::detectMarkers(imgs[i], board->dictionary, markerCorners, markerIds, params);
                // if (markerIds.size() == 0)
                //     continue;
                // cv::aruco::interpolateCornersCharuco(markerCorners, markerIds, imgs[i], board, charucoCorners, charucoIds);

                if (charucoIds.size() < 5)
                    continue;
                if (showImg)
                {
                    cv::Mat result = imgs[i].clone();
                    cv::aruco::drawDetectedCornersCharuco(result, charucoCorners, charucoIds, cv::Scalar(255, 0, 0));
                    cv::imwrite("result.jpg", result);
                    cv::resize(result, result, result.size() / 4);
                    // cv::imshow("result", result);
                    // cv::waitKey(0);
                }

                cornersCollect.push_back(charucoCorners);
                vector<cv::Point3f> objPts;
                for (int j = 0; j < charucoCorners.size(); j++)
                    objPts.push_back(chessBoardPoints[charucoIds[j]]);
                objPtsCollect.push_back(objPts);
                idsCollect.push_back(charucoIds);
            }
        };

    vector<vector<cv::Point3f>> objPtsCollect;
    vector<vector<cv::Point2f>> cornersCollect;
    vector<vector<int>> idsCollect;

    detectCharuco(imgs, objPtsCollect, cornersCollect, idsCollect);

    cv::Mat camK, camD;
    int calib_flags = 0;

    zlog_debug(this_zc, "objs %ld, corners %ld", objPtsCollect.size(), cornersCollect.size());

    vector<cv::Mat> camRs, camTs;
    cv::calibrateCamera(objPtsCollect, cornersCollect, imgSize, camK, camD, camRs, camTs, calib_flags,
            cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, DBL_EPSILON));

    cv::FileStorage fs_out(cfName, cv::FileStorage::WRITE);

    fs_out << "camK" << camK;
    fs_out << "camD" << camD;
    fs_out.release();

    zlog_debug(this_zc, "Done. Save calib file to %s", cfName.c_str());
    cout << "Done. Save calib file to " << cfName << endl;
    return 0;
}

int wpp_calib_stereo(int nDataset, vector<string> datasetDir, vector<string> calibFiles,
        const int camIndex, const int width, const int height,
        const int chessW, const int chessH, const float squreSize, const string cfName)
{
    cv::Size imgSize(width, height);
    cv::Size2d chessBoardSize(chessW, chessH);

    vector<cv::Point3f> chessBoardPoints;
    for (int i = 0; i < chessBoardSize.height; i++)
    {
        for (int j = 0; j < chessBoardSize.width; j++)
        {
            chessBoardPoints.push_back(cv::Point3f(j * squreSize, i * squreSize, 0));
        }
    }

    vector<cv::Mat> lImgs, rImgs;
    //-- load imgs
    for (int i = 0; i < nDataset; i++)
    {
        // printf(("loading image" + datasetDir[0] + to_string(i) + ".jpg\n").c_str());
        string imgName = datasetDir[0] + "/" + to_string(i) + ".jpg";
        cv::Mat tmp0 = cv::imread(imgName);
        // cv::Mat tmp0 = cv::imread(datasetDir[0] + to_string(i) + ".jpg");
        if (tmp0.empty()) {
            zlog_error(this_zc, "Cannot load image %s", imgName.c_str());
            gcode = WPP_ERR_NO_CALIB_IMAGE;
            gerror = imgName;
            return gcode;
        }
        // cv::rotate(tmp, tmp, cv::ROTATE_90_COUNTERCLOCKWISE);
        lImgs.push_back(tmp0);

        // printf(("loading image" + datasetDir[1] + to_string(i) + ".jpg\n").c_str());
        imgName = datasetDir[1] + "/" + to_string(i) + ".jpg";
        cv::Mat tmp1 = cv::imread(imgName);
        // cv::Mat tmp1 = cv::imread(datasetDir[1] + to_string(i) + ".jpg");
        if (tmp1.empty()) {
            zlog_error(this_zc, "Cannot load image %s", imgName.c_str());
            gcode = WPP_ERR_NO_CALIB_IMAGE;
            gerror = imgName;
            return gcode;
        }
        // cv::rotate(tmp, tmp, cv::ROTATE_90_COUNTERCLOCKWISE);
        rImgs.push_back(tmp1);
    }
    zlog_debug(this_zc, "loaded %d*2 images", nDataset);

    int squaresX = chessBoardSize.width + 1;
    int squaresY = chessBoardSize.height + 1;
    float squareLength = 0.04f;
    float markerLength = 0.02f;
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    cv::aruco::CharucoBoard board(cv::Size(squaresX, squaresY), squareLength, markerLength, dictionary);
    cv::aruco::CharucoDetector detector(board);
    // cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    // cv::Ptr<cv::aruco::CharucoBoard> board = cv::aruco::CharucoBoard::create(squaresX, squaresY, squareLength, markerLength, dictionary);
    // cv::Ptr<cv::aruco::DetectorParameters> params = cv::aruco::DetectorParameters::create();
    vector<int> markerIds;

    //-- detect
    auto detectCharuco = [&detector, &chessBoardPoints](vector<cv::Mat> &imgs, vector<vector<cv::Point3f>> &objPtsCollect, vector<vector<cv::Point2f>> &cornersCollect, vector<vector<int>> &idsCollect)
    {
        objPtsCollect.clear();
        cornersCollect.clear();

        for (int i = 0; i < imgs.size(); i++)
        {
            // printf("processing [%d / %d]\n", i + 1, imgs.size());
            // vector<int> markerIds;
            // vector<vector<cv::Point2f>> markerCorners;
            vector<cv::Point2f> charucoCorners;
            vector<int> charucoIds;
            detector.detectBoard(imgs[i], charucoCorners, charucoIds);
            // cv::aruco::detectMarkers(imgs[i], board->dictionary, markerCorners, markerIds, params);
            // cv::aruco::interpolateCornersCharuco(markerCorners, markerIds, imgs[i], board, charucoCorners, charucoIds);

            if (charucoIds.size() > 0)
            {
                cv::Mat result = imgs[i].clone();
                cv::aruco::drawDetectedCornersCharuco(result, charucoCorners, charucoIds, cv::Scalar(255, 0, 0));
            }
            else
            {
                cornersCollect.push_back(charucoCorners);
                vector<cv::Point3f> objPts;
                objPtsCollect.push_back(objPts);
                idsCollect.push_back(charucoIds);

                continue;
            }

            cornersCollect.push_back(charucoCorners);
            vector<cv::Point3f> objPts;
            for (int j = 0; j < charucoCorners.size(); j++)
                objPts.push_back(chessBoardPoints[charucoIds[j]]);
            objPtsCollect.push_back(objPts);
            idsCollect.push_back(charucoIds);
        }
    };

    vector<vector<cv::Point3f>> objPtsCollectL, objPtsCollectR;
    vector<vector<cv::Point2f>> cornersCollectL, cornersCollectR;
    vector<vector<int>> idsCollectL, idsCollectR;

    detectCharuco(lImgs, objPtsCollectL, cornersCollectL, idsCollectL);
    detectCharuco(rImgs, objPtsCollectR, cornersCollectR, idsCollectR);

    cv::Mat camK, camD, cam2K, cam2D;
    // int calib_flags = 0;

    {
        cv::FileStorage fs(calibFiles[0], cv::FileStorage::READ);
        fs["camK"] >> camK;
        fs["camD"] >> camD;
        fs.release();
    }
    {
        cv::FileStorage fs(calibFiles[1], cv::FileStorage::READ);
        fs["camK"] >> cam2K;
        fs["camD"] >> cam2D;
        fs.release();
    }

    zlog_debug(this_zc, "stereo calib");
    vector<vector<cv::Point3f>> objPtsCollectStereo;
    vector<vector<cv::Point2f>> cornersCollectLStereo, cornersCollectRStereo;
    zlog_debug(this_zc, "objs %ld, idsL %ld, idsR %ld",
            objPtsCollectL.size(), idsCollectL.size(), idsCollectR.size());
    for (int ni = 0; ni < objPtsCollectL.size(); ni++)
    {
        vector<cv::Point3f> objPts;
        vector<cv::Point2f> cornersL, cornersR;
        for (int i = 0; i < idsCollectL[ni].size(); i++)
        {
            for (int j = 0; j < idsCollectR[ni].size(); j++)
            {
                //-- find a corner with the same id
                if (idsCollectL[ni][i] == idsCollectR[ni][j])
                {
                    objPts.push_back(objPtsCollectL[ni][i]);
                    cornersL.push_back(cornersCollectL[ni][i]);
                    cornersR.push_back(cornersCollectR[ni][j]);
                }
            }
        }
        if (objPts.size() == 0)
            continue;
        objPtsCollectStereo.push_back(objPts);
        cornersCollectLStereo.push_back(cornersL);
        cornersCollectRStereo.push_back(cornersR);
    }
    cv::Mat E, F;
    cv::Mat R21, T21;
    cv::stereoCalibrate(objPtsCollectStereo, cornersCollectLStereo,
            cornersCollectRStereo, camK, camD, cam2K, cam2D, imgSize,
            R21, T21, E, F, cv::CALIB_FIX_INTRINSIC,
            cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 1000, DBL_EPSILON));

    zlog_debug(this_zc, "stereoRectify");
    cv::Mat R1, R2, P1, P2, Q;
    // cv::stereoRectify(camK, camD, cam2K, cam2D, imgSize, R21, T21, R1, R2, P1, P2, Q, 0);
    cv::stereoRectify(camK, camD, cam2K, cam2D, imgSize, R21, T21, R1, R2, P1, P2, Q, 0, 0);
    cv::Mat map1L, map1R, map2L, map2R;
    cv::initUndistortRectifyMap(camK, camD, R1, P1, imgSize, CV_32FC1, map1L, map2L);
    cv::initUndistortRectifyMap(cam2K, cam2D, R2, P2, imgSize, CV_32FC1, map1R, map2R);

    cv::Mat udImg;
    // cv::imshow("udImg", lImgs[nDataset - 2]);
    // cv::waitKey(0);
    cv::remap(lImgs[nDataset - 2], udImg, map1L, map2L, cv::INTER_LINEAR);
    cv::imwrite("udImgL.jpg", udImg);
    cv::remap(rImgs[nDataset - 2], udImg, map1R, map2R, cv::INTER_LINEAR);
    cv::imwrite("udImgR.jpg", udImg);

    cv::FileStorage fs_out(cfName, cv::FileStorage::WRITE);

    fs_out << "camK" << camK;
    fs_out << "camD" << camD;
    fs_out << "cam2K" << cam2K;
    fs_out << "cam2D" << cam2D;
    fs_out << "R21" << R21;
    fs_out << "T21" << T21;

    fs_out << "R1" << R1;
    fs_out << "R2" << R2;
    fs_out << "P1" << P1;
    fs_out << "P2" << P2;
    fs_out.release();

    zlog_debug(this_zc, "Done. Save stereo calib file to %s", cfName.c_str());
    cout << "Done. Save stereo calib file to " << cfName << endl;

    float mean_err, max_err;
    int rc = wpp_calib_verify(cfName, lImgs[nDataset - 1], rImgs[nDataset - 1],
            mean_err, max_err, gCalibThresh);
    zlog_debug(this_zc, "Got mean error %.1f%%, required %.1f%%. %s",
           mean_err * 100, gCalibThresh * 100, rc == 0 ? "Passed":"Not passed");
    return rc;
}

int wpp_calib3(vector<string> datasetDir, string calibDir,
        int nDataset, vector<int> cameras, vector<string> &calibFiles,
        const int width = 4024,
        const int height = 3036,
        const int chessW = 22,
        const int chessH = 17,
        const float squreSize = 0.04)
{
    int rc = 0;
    vector<string> cfNames;
    for (int i = 0; i < 3; i++) {
        vector<int> n = {nDataset};
        vector<string> d = {datasetDir[i]};
        string cfName = calibDir + "/calib" + to_string(cameras[i]) + ".xml";
        cfNames.push_back(cfName);
        rc = wpp_calib_mono(n, d, cameras[i], width, height,
                chessW, chessH, squreSize, cfName);
        if (rc) return rc;
    }

    for (int i = 0; i < 2; i++) {
        vector<string> d = {datasetDir[i], datasetDir[i+1]};
        vector<string> calibMonos = {cfNames[i], cfNames[i+1]};
        string cfName = calibDir + "/calib" + to_string(cameras[i])
            + to_string(cameras[i+1]) + ".xml";
        rc = wpp_calib_stereo(nDataset, d, calibMonos, cameras[i], width, height,
                chessW, chessH, squreSize, cfName);
        if (rc) return rc;
        calibFiles.push_back(cfName);
    }

    return rc;
}

int wpp_calib_verify3(vector<string> datasetDir, int nDataset,
        vector<int> cameras, vector<string> calibFiles,
        vector<float> &means, vector<float> &maxs,
        const int chessW = 22,
        const int chessH = 17,
        const float squreSize = 0.04)
{
    int rc = 0;
    vector<string> cfNames;
    float mean_err, max_err, thresh_err = gCalibThresh;

    for (int i = 0; i < 2; i++) {
        string d1 = datasetDir[i];
        string d2 = datasetDir[i+1];
        for (int j = 0; j < nDataset; j++) {
            cv::Mat imgL = cv::imread(d1 + "/" + to_string(j) + ".jpg");
            cv::Mat imgR = cv::imread(d2 + "/" + to_string(j) + ".jpg");
            if (imgL.empty() || imgR.empty()) {
                zlog_error(this_zc, "Cannot load image for calib verify");
                gcode = WPP_ERR_NO_CALIB_IMAGE;
                gerror = d1 + d2;
                return gcode;
            }
            rc = wpp_calib_verify(calibFiles[i], imgL, imgR,
                    mean_err, max_err, thresh_err, chessW, chessH, squreSize);
            if (rc) return rc;
            means.push_back(mean_err);
            maxs.push_back(max_err);
        }
    }

    return rc;
}



