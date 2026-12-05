#ifndef __TARGET_TRACK_H__
#define __TARGET_TRACK_H__

#include "stdint.h"

#ifndef TRUE
#define TRUE                        (1U)
#endif

#ifndef FALSE
#define FALSE                       (0U)
#endif


/* 最大轨迹数 */
#define TARGET_TRACK_NUM            (3)


/* 最佳匹配距离 */
#define DEFAULT_BEST_MATCH_DISTANCE          (0.2f)
/* 最大匹配距离 */
#define DEFAULT_MAX_MATCH_DISTANCE           (1.3f)
/* 最小匹配概率 */
#define DEFAULT_MIN_ACCE_MATCH_PRO           ((BEST_MATCH_DISTANCE * BEST_MATCH_DISTANCE) / MAX_MATCH_DISTANCE)


typedef struct
{
    float       Px;/* X 坐标（米） */
    float       Py;/* Y 坐标（米） */
    float       range;/* 距离索引 */
    float       velocity; /* 速度（米/秒） */
    float       az;/* 角度值 */
    float       pwr;/* 能量值 */
}TARGET_T;


typedef struct
{
    float K[4][2];
    float R[2][2];
    float X[4][1]; /* 0 -- xpos, 1 -- ypos, 2 -- xspeed, 3 -- yspeed */
    float P[4][4];
}KF_T;



typedef struct
{
    uint32_t id;
    uint32_t valid;
    uint32_t weight;
    uint32_t fade;
    uint32_t match;
    uint32_t build;
    uint32_t track_lock;
    float    Px_filter;
    float    Py_filter;
    float    Vx_filter;
    float    Vy_filter;
    float    velocity;
    float    range;
    float    pwr;
    float    last_Px;
    float    last_Py;
    float    probablity;
    float    best_match_dis;
    float    max_match_dis;
    float    min_match_pro;
    KF_T     kf;
}TRACK_T;


/***************************************************************************
 @名称；TargetTrackFilter
 @功能：目标轨迹跟踪处理
 @参数：pTarList：目标结构体列表
        pTrackList：轨迹结构体列表
        tar_num：目标数目
 @返回：无
 @作者：duonian.hu@iclegend.com copied from python by tao.chen@iclegend.com
****************************************************************************/
void TargetTrackFilter(TARGET_T* pTarList, TRACK_T* pTrackList, uint32_t tar_num);


#endif
