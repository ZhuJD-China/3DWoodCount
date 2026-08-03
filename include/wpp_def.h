#ifndef _WPP_ERR_H_
#define _WPP_ERR_H_
#include "zlog.h"

extern zlog_category_t *this_zc;
extern int gcode;
extern std::string gerror;

#define DEPTH_INIT_INPUT_H 532
#define DEPTH_INIT_INPUT_W 700
#define DEPTH_NEXT_INPUT_H 1064
#define DEPTH_NEXT_INPUT_W 1400
                            
#define WPP_CONF_SAVE       "./conf.all"

#define WPP_DIR_DATA        "./data/"
#define WPP_DIR_RESULT      "./result/"
#define WPP_DIR_CONFIG      "./config/"

#define WPP_RECG_SUF         "_recg.jpg"
#define WPP_CALC_SUF         "_analysis.jpg"
#define WPP_CALC_ALGO_SUF    "_recg_algo.jpg"

#define WPP_RECG_CSV_SUF     "_recg.csv"
#define WPP_CALC_CSV_SUF     "_analysis.csv"

#define WPP_RECTIFIED_SUF    "_rectified.jpg"
#define WPP_RECTIFIED_LM_SUF "_rectified.json"

#define WPP_DEPTH_TIFF_SUF   "_depth.tiff"
#define WPP_DEPTH_JPG_SUF    "_depth_norm.jpg"

#define WPP_2D3D_JSON_SUF    "_data2D3D.json"
#define WPP_CALIB_JSON_SUF   "_datacalib.json"
#define WPP_SEND_JSON_SUF    "_datasend.json"

typedef enum {
    WPP_ERR_BASIC_START         = 6000,
    WPP_ERR_NO_RECTIFY_IMG      = 6001,
    WPP_ERR_NO_CPF              = 6002,
    WPP_ERR_CPF_PARAM_ERROR     = 6003,
    WPP_ERR_WRITE_FILE          = 6004,
    WPP_ERR_NO_CALIB_FILE       = 6005,
    WPP_ERR_MQTT_PRARM_ERR      = 6006,
    WPP_ERR_PARSE_TASK_ERR      = 6007,

    WPP_ERR_CALC_START          = 6100,
    WPP_ERR_CALC_CUDA_ERR       = 6101,
    WPP_ERR_WPP_CNT_ZERO        = 6102,
    WPP_ERR_CONTOURS_ZERO       = 6103,
    WPP_ERR_MATCH_CAL_ERR       = 6104,

    WPP_ERR_CALIB_START         = 6200,
    WPP_ERR_NO_CALIB_IMAGE      = 6201,
    WPP_ERR_BAD_CALIB_IMAGE     = 6202,
    WPP_ERR_CALIB_API           = 6203,
    WPP_ERR_CALIB_RESULT        = 6204,

    WPP_ERR_OTHERS_START        = 6300,
    WPP_ERR_CV_EXCEPTION        = 6301,
    WPP_ERR_SYSTEM_BUSY         = 6302,
    WPP_ERR_UNKNOWN_EXCEPTION   = 6303,
    WPP_ERR_NOT_EXIST           = 6304,

    WPP_ERR_API                 = 6400,
    WPP_ERR_API_RECTIFY         = 6401,
    WPP_ERR_API_GEN_DEPTH       = 6402,
    WPP_ERR_API_CREATECLOUD     = 6403,
    WPP_ERR_API_MATCH           = 6404,
    WPP_ERR_API_TRANSCLOUD      = 6405,
    WPP_ERR_API_MERGECLOUD      = 6406,
    WPP_ERR_API_PROCESSGROUP    = 6407,

    WPP_ERR_MAX                 = 6999
} WPP_ERR_CODE_T;

#endif
