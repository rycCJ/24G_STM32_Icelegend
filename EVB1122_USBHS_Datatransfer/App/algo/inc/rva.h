/**
  ******************************************************************************
  * @file           : rva.h
  * @author         : iclm team
  * @brief          : rva head file
  ******************************************************************************
  */

#ifndef __RVA_H__
#define __RVA_H__

#include <stdint.h>

/* debug使用，传输RDMAP */
//#define TRANSFER_RDMAP
#ifdef TRANSFER_RDMAP
//#define SINGLE_CHANNEL
#endif


/* FFT点数 & chirp数 */
#define REPORT_INTERVAL         (1)
#define FFT_POINT               (25)
/* 距离门起始结束索引 */
#define START_IDX               (2)
#define END_IDX                 (23)

#define CHIRP_MAX               (64)
#define D2FFT_NUM               (64)


/* SoC 接收通道数 */
#define CHANNEL_NUM             (2)


/* 速度 & 距离分辨率 */
#define VELOCITY_RESOLUTION     (0.08f)     
#define RANGE_RESOLUTION        (36)        // cm

/* 探测区域范围 */
#define LIMIT_XN                (-510)      // cm
#define LIMIT_XP                 (510)     
#define LIMIT_Y                  (800)


#ifndef TRUE
#define TRUE                    (1)
#endif

#ifndef FALSE
#define FALSE                   (0)
#endif

typedef uint32_t                BOOL_T;
typedef float                   float32_t;
typedef double                  float64_t;

typedef struct COMPLEX16
{
    int16_t re;
    int16_t im;
} COMPLEX16_T;

typedef struct COMPLEX32
{
    int32_t re;
    int32_t im;
} COMPLEX32_T;

typedef struct COMPLEXFLOAT
{
    float re;
    float im;
}COMPLEXFLOAT_T;

typedef struct RVA
{
    uint8_t     ridx;
    uint8_t     idx_dpl;
    uint16_t    valid;
    float32_t   seta_out;
    float32_t   xpos;
    float32_t   ypos;
    float32_t   pwr;

} RVA_T;

typedef struct PROTOCOL
{
    uint16_t head;
    uint16_t cnt;
    struct
    {
        int16_t x_pos;
        int16_t y_pos;
        int16_t velocity;
        uint16_t resolution;
    }target[3];
    uint16_t tail;
}PROTOCOL_T;


typedef struct TARGETSINFO
{
    struct
    {
        int16_t pos_x;
        int16_t pos_y;
        uint8_t pwr;
    }target[3];
}TARGETSINFO_T;



void RVA_Init(void);
void RVA_Calc(uint8_t *pbuf, uint16_t bufLen, uint8_t channel, int16_t index, PROTOCOL_T* pOut, BOOL_T *bReport);
float32_t cmsis_euclidean_distance(float32_t x1, float32_t y1, float32_t x2, float32_t y2);
#endif
