#ifndef _UTILZFUNC_H
#define _UTILZFUNC_H

#include "stdint.h"
#include "stdbool.h"
#define M_PI 3.1415926

float ClampF(float x, float xmin, float xmax);
float WrapPi(float angle);
float unWrap(float angle); 

float Norm3(const float *v);
float Dot3(const float *a, const float *b);
void Cross3(const float *a, const float *b, float *c);
uint8_t Normalize3(float *v);
void RotateAxis(const float *axis, float angle, const float *v,float *out);

void Mat3Vec(const float A[3][3], const float *x, float *y);
void Mat3TVec(const float A[3][3], const float *x, float *y);
void Mat3MulTransB(const float A[3][3], const float B[3][3], float C[3][3]);
void Mat3Mul(const float *A, const float *B, float *C);
void Mat3Transpose(const float *A, float *AT); 
bool Mat3Inv(const float *A, float *invA);

void NormalizeQuat(float *q);
void QuatConj(const float *q, float *out);
void QuatMul(const float *a, const float *b,float *out);
void RelativeQuat(const float *quat1, const float *quat2, float *out);
void QuatToMatrix(const float q[4], float R[3][3]);
void quatSetToIdentity(float *out);
void quatApplyDelta(const float q[4], float delta, float *out);
void quatRotate(const float q[4], const float v[3], float *out);

#endif /*UTILZFUNC_H*/