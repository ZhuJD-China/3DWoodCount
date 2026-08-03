#ifndef __WPP_CALIB_H__
#define __WPP_CALIB_H__

extern float gCalibThresh; // threshhold to check if caliberation passed the verify.

/**
 * @brief caliberation for one camera
 * @param [in] nDataset, photo count for echo directory (datasetDir)
 * @param [in] datasetDir, photo directories list
 * @param [in] camIndex, index for the camera to caliberate
 * @param [in] width, height, size of the photos
 * @param [in] chessW, chessH, size of the chess board
 * @param [in] squreSize, size of the squre in chess board
 * @param [in] cfName, caliberation file name to be saved
 * @return 0 for success, others for failed, see details in wpp_def.h
 */
int wpp_calib_mono(vector<int> nDataset, vector<string> datasetDir,
        const int camIndex, const int width, const int height,
        const int chessW, const int chessH, const float squreSize, const string cfName);

/**
 * @brief caliberation for two cameras
 * @param [in] nDataset, photo count
 * @param [in] datasetDir, photo directories of the two cameras
 * @param [in] calibFiles, mono caliberation files of the two cameras
 * @param [in] camIndex, index for the camera pair to caliberate
 * @param [in] width, height, size of the photos
 * @param [in] chessW, chessH, size of the chess board
 * @param [in] squreSize, size of the squre in chess board
 * @param [in] cfName, caliberation file name to be saved
 * @return 0 for success, others for failed, see details in wpp_def.h
 */
int wpp_calib_stereo(int nDataset, vector<string> datasetDir, vector<string> calibFiles,
        const int camIndex, const int width, const int height,
        const int chessW, const int chessH, const float squreSize, const string cfName);

/**
 * @brief caliberation for three cameras in one group (123, 345, 567, 789)
 * @param [in] datasetDir, photo directories of the three cameras
 * @param [in] calibDir, directory name where caliberation files are saved
 * @param [in] nDataset, photo count in every directory
 * @param [in] cameras, index list for the cameras to caliberate
 * @param [out] calibFiles, caliberation files names (2 names)
 * @param [in] width, height, size of the photos
 * @param [in] chessW, chessH, size of the chess board
 * @param [in] squreSize, size of the squre in chess board
 * @return 0 for success, others for failed, see details in wpp_def.h
 */
int wpp_calib3(vector<string> datasetDir, string calibDir,
        int nDataset, vector<int> cameras, vector<string> &calibFiles,
        const int width = 4024,
        const int height = 3036,
        const int chessW = 22,
        const int chessH = 17,
        const float squreSize = 0.04);

/**
 * @brief caliberation verify for a pair of cameras
 * @param [in] calibFileName, stereo caliberation file name
 * @param [in] imgL, imgR, a pair of photos for the two cameras
 * @param [out] mean_err, average error of the verify result
 * @param [out] max_err, maximum error of the verify result
 * @param [in] thresh_err, threshhold of the average error
 * @param [in] chessW, chessH, size of the chess board
 * @param [in] squreSize, size of the squre in chess board
 * @return 0 for success, others for failed, see details in wpp_def.h
 */
int wpp_calib_verify(string calibFileName, cv::Mat &imgL, cv::Mat &imgR,
        float &mean_err, float &max_err, float thresh_err,
        const int chessW = 22,
        const int chessH = 17,
        const float squreSize = 0.04);

/**
 * @brief caliberation verify for a group of cameras (3)
 * @param [in] datasetDir, photo directories of the three cameras
 * @param [in] nDataset, photo count in every directory
 * @param [in] cameras, index list for the cameras to caliberate
 * @param [in] calibFiles, caliberation files names (2 names)
 * @param [out] means, average error list of the verify result
 * @param [out] maxs, maximum error list of the verify result
 * @param [in] chessW, chessH, size of the chess board
 * @param [in] squreSize, size of the squre in chess board
 * @return 0 for success, others for failed, see details in wpp_def.h
 */
int wpp_calib_verify3(vector<string> datasetDir, int nDataset,
        vector<int> cameras, vector<string> calibFiles,
        vector<float> &means, vector<float> &maxs,
        const int chessW = 22,
        const int chessH = 17,
        const float squreSize = 0.04);

#endif
