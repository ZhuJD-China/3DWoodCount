#include "wpp_api.h"
#include "wpp_ai.h"

zlog_category_t *this_zc;

int main(int argc, char **argv)
{
    int rc; 

    rc = zlog_init("./zlog.conf"); 
    if (rc) { 
        printf("init failed %d\n", rc); 
        return -1; 
    } 

    this_zc = zlog_get_category("wpp"); 
    if (!this_zc) { 
        printf("get wpp zlog fail\n"); 
        zlog_fini(); 
        return -2; 
    } 
    zlog_debug(this_zc, "wpp zlog is starting."); 

    // rc = calc2("./res2/");
    if (argc == 1)
        rc = calcYaml("./");
    else if (argc == 2) {
        char cmd[128];
        sprintf(cmd, "mkdir -p %s", argv[1]);
        rc = system(cmd);
        rc = calcYaml(argv[1]);
    }

    zlog_fini(); 

    return rc;
}


