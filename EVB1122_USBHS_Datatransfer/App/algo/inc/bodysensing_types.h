#ifndef __BODYSENSING_TYPES_H__
#define __BODYSENSING_TYPES_H__

#include <stdint.h>
#include <stddef.h>
#include <string.h>


#define     ONEFFT_POINT        25
#define     FRAME_DEPTH         64
#define     HALF_FRAME_DEPTH    32
#define     CHIRP_HALF          (FRAME_DEPTH >> 1)

#define     ROI_MIN             2
#define     NOCOHERENTLEN       50

//typedef struct COMPLEXFLOAT
//{
//    float real;
//    float imag;
//}COMPLEXFLOAT_T;

//typedef struct COMPLEX16
//{
//    int16_t real;
//    int16_t imag;
//}COMPLEX16_T;

//typedef struct COMPLEX32
//{
//    int32_t real;
//    int32_t imag;
//}COMPLEX32_T;

typedef struct COMPLEX64
{
    int64_t real;
    int64_t imag;
}COMPLEX64_T;

#endif
