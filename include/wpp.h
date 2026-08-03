#ifndef _WPP_H_
#define _WPP_H_

#define N_RETRY_ATTEMPTS    5
#define QOS                 1
#define DEFUALT_N_THREADS   8
#define DEF_UUID_LENGTH     24

#define TOPIC_WPP_WILL      "wyzl/wpp/will"
#define TOPIC_WPP_HB        "wyzl/wpp/heartbeat"

#define TOPIC_LOG_CLEAR     "wyzl/wpp/clearlog"
#define TOPIC_GET_VER       "wyzl/wpp/version"
#define TOPIC_GET_VER_RES   "wyzl/wpp/version_res"

#define TOPIC_WPP_ONE       "wyzl/wpp/group_one"
#define TOPIC_WPP_ALL       "wyzl/wpp/group_all"
#define TOPIC_WPP_REQ       "wyzl/wpp/result_req"
#define TOPIC_WPP_RESP      "wyzl/wpp/result_resp"
#define TOPIC_WPP_ERR       "wyzl/wpp/result_error"
#define TOPIC_WPP_CALIB1    "wyzl/wpp/calib1"
#define TOPIC_WPP_CALIB2    "wyzl/wpp/calib2"
#define TOPIC_WPP_STATE     "wyzl/wpp/state"
#define TOPIC_WPP_STATE_RES "wyzl/wpp/state_res"
#define TOPIC_WPP_CLEAR     "wyzl/wpp/clear"

#define TOPIC_WPP_CALIB     "wyzl/wpp/calib"
#define TOPIC_WPP_CALIB_RES "wyzl/wpp/calib_res"
#define TOPIC_WPP_CA_CH     "wyzl/wpp/calib/check"
#define TOPIC_WPP_CA_CH_RES "wyzl/wpp/calib/check_res"

#define DEF_CALIB_DIR       "./calibs"
#define DEF_TASKS_DIR       "./tasks/"
#define WPP_TASK_OPING      "operating.json"
#define WPP_TASK_DONE       "done"
#define WPP_TASK_LAST       "last"
#define DEF_TASK_OPING      DEF_TASKS_DIR WPP_TASK_OPING
#define DEF_TASK_DONE       DEF_TASKS_DIR WPP_TASK_DONE
#define DEF_TASK_LAST       DEF_TASKS_DIR WPP_TASK_LAST

#define DEF_DUMPS_DIR       "./crash_record/"
#define WPP_DUMPS_CRASH     "crash.json"


#define WPP_TASK_CLEAR_CMD  "rm -rf tasks/*"

#endif
