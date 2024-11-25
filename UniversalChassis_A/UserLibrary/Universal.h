#ifndef _UNIVERSAL_H_
#define _UNIVERSAL_H_

/**
 * @attention   ²ÉÓÃGB2312×Ö·û¼¯±àÂë
 */

#include "stdint.h"

#define RAD2DEG(rad) (rad / (2 * PI) * 360.f)
#define DEG2RAD(deg) (deg / 360.f * (2 * PI))

int Constrain(int val, int max, int min);
float ConstrainF(float val, float max, float min);
int AngleWrap(int val, int max);
float AngleWrapF(float val, float max);
int AngleDiff(int a, int b, int max);
float AngleDiffF(float a, float b, float max);

#endif
