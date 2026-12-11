/*
 * SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 * SPDX-License-Identifier: MIT
 *
 * Embedded-C adaptation of the 6D path of VQF (gyro + accelerometer only).
 * The algorithm and default parameters follow the current VQF MATLAB implementation.
 */

#include "vqf9d.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "utilzfunc.h"

#define M_SQRT2 1.4142136f
#define VQF9D_EPS FLT_EPSILON


static void VQF9D_filter_coeffs(float tau, float Ts, float b[3], float a[2])
{
    if (tau < Ts * 0.5f) {
        b[0] = 1.0f;
        b[1] = 0.0f;
        b[2] = 0.0f;
        a[0] = 0.0f;
        a[1] = 0.0f;
        return;
    }
		float fc = M_SQRT2 / (2.0f * M_PI * tau);
		float C = tanf(M_PI * fc * Ts);
		float D = C*C + M_SQRT2*C + 1.0f;
		float b0 = C*C / D;
		b[0] = b0;
		b[1] = 2.0f*b0;
		b[2] = b0;
		a[0] = 2.0f*(C*C - 1.0f) / D;
		a[1] = (1.0f - M_SQRT2*C + C*C) / D;
}

static void VQF9D_filter_reset(VQF9D_FilterState *state)
{
    memset(state, 0, sizeof(*state));
    state->initialized = false;
    state->count = 0U;
}

static void VQF9D_filter_initial_state(float x0, const float b[3], const float a[2], float *z1, float *z2)
{
    *z1 = x0 * (1.0f - b[0]);
    *z2 = x0 * (b[2] - a[1]);
}

static void VQF9D_filter_vec(const float *x, size_t n, float tau, float Ts, const float b[3], const float a[2], VQF9D_FilterState *state, float *out)
{
    size_t i;

    if (!state->initialized) {
        state->count++;
        for (i = 0; i < n; ++i) {
            state->sum[i] += x[i];
            out[i] = state->sum[i] / (float)state->count;
        }

        if ((float)state->count * Ts >= tau) {
            for (i = 0; i < n; ++i) VQF9D_filter_initial_state(out[i], b, a, &state->z1[i], &state->z2[i]);
            state->initialized = true;
        }
        return;
    }

    for (i = 0; i < n; ++i) {
        float y = b[0]*x[i] + state->z1[i];
        state->z1[i] = b[1]*x[i] - a[0]*y + state->z2[i];
        state->z2[i] = b[2]*x[i] - a[1]*y;
        out[i] = y;
    }
}

static void VQF9D_bias_update(VQF9D *vqf, const float accEarth[3], const float RlpIn[3][3], const float biasLpIn[2])
{
    float R[3][3];
    float e[3] = {0.0f, 0.0f, 0.0f};
    float w[3] = {-1.0f, -1.0f, -1.0f};
    float biasClip = vqf->params.biasClip * M_PI / 180.0f;
    float RT[3][3], PRt[3][3], RP[3][3], S[3][3], invS[3][3], K[3][3], KR[3][3], KRP[3][3];
    float newBias[3];
    size_t i;

    memcpy(R, RlpIn, sizeof(R));

    if (vqf->restDetected && vqf->params.restBiasEstEnabled) {
        e[0] = vqf->restLastGyrLp[0] - vqf->bias[0];
        e[1] = vqf->restLastGyrLp[1] - vqf->bias[1];
        e[2] = vqf->restLastGyrLp[2] - vqf->bias[2];
        memset(R, 0, sizeof(R));
        R[0][0] = R[1][1] = R[2][2] = 1.0f;
        w[0] = w[1] = w[2] = vqf->coeffs.biasRestW;
    } else if (vqf->params.motionBiasEstEnabled) {
        e[0] = -accEarth[1]/vqf->coeffs.accTs + biasLpIn[0] - (R[0][0]*vqf->bias[0] + R[0][1]*vqf->bias[1] + R[0][2]*vqf->bias[2]);
        e[1] =  accEarth[0]/vqf->coeffs.accTs + biasLpIn[1] - (R[1][0]*vqf->bias[0] + R[1][1]*vqf->bias[1] + R[1][2]*vqf->bias[2]);
        e[2] = -(R[2][0]*vqf->bias[0] + R[2][1]*vqf->bias[1] + R[2][2]*vqf->bias[2]);
        w[0] = vqf->coeffs.biasMotionW;
        w[1] = vqf->coeffs.biasMotionW;
        w[2] = vqf->coeffs.biasVerticalW;
    }

    if (vqf->biasP[0][0] < vqf->coeffs.biasP0) vqf->biasP[0][0] += vqf->coeffs.biasV;
    if (vqf->biasP[1][1] < vqf->coeffs.biasP0) vqf->biasP[1][1] += vqf->coeffs.biasV;
    if (vqf->biasP[2][2] < vqf->coeffs.biasP0) vqf->biasP[2][2] += vqf->coeffs.biasV;

    if (w[0] < 0.0f) return;

    for (i = 0; i < 3; ++i) e[i] = ClampF(e[i], -biasClip, biasClip);

    Mat3Transpose(&R[0][0], &RT[0][0]);
    Mat3Mul(&vqf->biasP[0][0], &RT[0][0], &PRt[0][0]);
    Mat3Mul(&R[0][0], &vqf->biasP[0][0], &RP[0][0]);
    Mat3Mul(&RP[0][0], &RT[0][0], &S[0][0]);
    S[0][0] += w[0];
    S[1][1] += w[1];
    S[2][2] += w[2];

		if (!Mat3Inv(&S[0][0], &invS[0][0])) return;
    Mat3Mul(&PRt[0][0], &invS[0][0], &K[0][0]);

    newBias[0] = vqf->bias[0] + K[0][0]*e[0] + K[0][1]*e[1] + K[0][2]*e[2];
    newBias[1] = vqf->bias[1] + K[1][0]*e[0] + K[1][1]*e[1] + K[1][2]*e[2];
    newBias[2] = vqf->bias[2] + K[2][0]*e[0] + K[2][1]*e[1] + K[2][2]*e[2];

    Mat3Mul(&K[0][0], &R[0][0], &KR[0][0]);
    Mat3Mul(&KR[0][0], &vqf->biasP[0][0], &KRP[0][0]);
    for (i = 0; i < 3; ++i) {
        size_t j;
        for (j = 0; j < 3; ++j) vqf->biasP[i][j] -= KRP[i][j];
    }

    /* Preserve symmetry against float round-off. */
    vqf->biasP[0][1] = vqf->biasP[1][0] = 0.5f*(vqf->biasP[0][1] + vqf->biasP[1][0]);
    vqf->biasP[0][2] = vqf->biasP[2][0] = 0.5f*(vqf->biasP[0][2] + vqf->biasP[2][0]);
    vqf->biasP[1][2] = vqf->biasP[2][1] = 0.5f*(vqf->biasP[1][2] + vqf->biasP[2][1]);

    vqf->bias[0] = ClampF(newBias[0], -biasClip, biasClip);
    vqf->bias[1] = ClampF(newBias[1], -biasClip, biasClip);
    vqf->bias[2] = ClampF(newBias[2], -biasClip, biasClip);
}

void VQF9D_GetDefaultParams(VQF9D_Params *params)
{
    if (params == NULL) return;
    params->tauAcc = 3.0;
    params->tauMag = 9.0f;
    params->motionBiasEstEnabled = true;
    params->restBiasEstEnabled = true;
    params->magDistRejectionEnabled = false;
    params->biasSigmaInit = 0.5f;
    params->biasForgettingTime = 100.0f;
    params->biasClip = 2.0f;
    params->biasSigmaMotion = 0.1f;
    params->biasVerticalForgettingFactor = 0.0001f;
    params->biasSigmaRest = 0.03f;
    params->restMinT = 1.5f;
    params->restFilterTau = 0.5f;
    params->restThGyr = 2.0f;
    params->restThAcc = 0.5f;
    params->magCurrentTau = 0.05f;
    params->magRefTau = 20.0f;
    params->magNormTh = 0.1f;
    params->magDipTh = 10.0f;
    params->magNewTime = 20.0f;
    params->magNewFirstTime = 5.0f;
    params->magNewMinGyr = 20.0f;
    params->magMinUndisturbedTime = 0.5f;
    params->magMaxRejectionTime = 60.0f;
    params->magRejectionFactor = 2.0f;
}

void VQF9D_Reset(VQF9D *vqf)
{
    if (vqf == NULL) return;

    vqf->gyrQuat[0]=1.0f; vqf->gyrQuat[1]=0.0f; vqf->gyrQuat[2]=0.0f; vqf->gyrQuat[3]=0.0f;
    vqf->accQuat[0]=1.0f; vqf->accQuat[1]=0.0f; vqf->accQuat[2]=0.0f; vqf->accQuat[3]=0.0f;
    vqf->delta = 0.0f;
    vqf->kMagInit = 1.0f;
    vqf->lastMagDisAngle = 0.0f;
    vqf->lastMagCorrAngularRate = 0.0f;
    vqf->magDistDetected = false;
    vqf->magRefNorm = 43.0f;
    vqf->magRefDip = 0.0f;
    vqf->magUndisturbedT = 0.0f;
    vqf->magRejectT = vqf->params.magMaxRejectionTime;
    vqf->magCandidateNorm = -1.0f;
    vqf->magCandidateDip = 0.0f;
    vqf->magCandidateT = 0.0f;
    vqf->magNormDip[0] = vqf->magNormDip[1] = 0.0f;
    VQF9D_filter_reset(&vqf->magNormDipLpState);

    memset(vqf->lastAccLp, 0, sizeof(vqf->lastAccLp));
    VQF9D_filter_reset(&vqf->accLpState);
    vqf->lastAccCorrAngularRate = 0.0f;

    memset(vqf->bias, 0, sizeof(vqf->bias));
    memset(vqf->biasP, 0, sizeof(vqf->biasP));
    vqf->biasP[0][0] = vqf->coeffs.biasP0;
    vqf->biasP[1][1] = vqf->coeffs.biasP0;
    vqf->biasP[2][2] = vqf->coeffs.biasP0;
    VQF9D_filter_reset(&vqf->motionBiasEstRLpState);
    VQF9D_filter_reset(&vqf->motionBiasEstBiasLpState);

    vqf->restDetected = false;
    vqf->restLastSquaredDeviations[0] = 0.0f;
    vqf->restLastSquaredDeviations[1] = 0.0f;
    vqf->restT = 0.0f;
    memset(vqf->restLastGyrLp, 0, sizeof(vqf->restLastGyrLp));
    memset(vqf->restLastAccLp, 0, sizeof(vqf->restLastAccLp));
    VQF9D_filter_reset(&vqf->restGyrLpState);
    VQF9D_filter_reset(&vqf->restAccLpState);
}

bool VQF9D_Init(VQF9D *vqf, float gyrTs, float accTs, float magTs, const VQF9D_Params *params)
{
    float pMotion, pRest;

    if (vqf == NULL || gyrTs <= 0.0f) return false;
    if (accTs <= 0.0f) accTs = gyrTs;
    if (magTs <= 0.0f) magTs = gyrTs;

    memset(vqf, 0, sizeof(*vqf));
    if (params != NULL) vqf->params = *params;
    else VQF9D_GetDefaultParams(&vqf->params);

    if (vqf->params.tauAcc <= 0.0f || vqf->params.restFilterTau <= 0.0f ||
        vqf->params.biasForgettingTime <= 0.0f ||
        vqf->params.magRefTau <= 0.0f || vqf->params.magCurrentTau < 0.0f ||
        vqf->params.magRejectionFactor <= 0.0f) return false;

    vqf->coeffs.gyrTs = gyrTs;
    vqf->coeffs.accTs = accTs;
    vqf->coeffs.magTs = magTs;
    vqf->coeffs.kMag = (vqf->params.tauMag < 0.0f) ? 0.0f :
                       ((vqf->params.tauMag == 0.0f) ? 1.0f :
                        (1.0f - expf(-magTs / vqf->params.tauMag)));
    vqf->coeffs.kMagRef = (1.0f - expf(-magTs / vqf->params.magRefTau));
    VQF9D_filter_coeffs(vqf->params.tauAcc, accTs, vqf->coeffs.accLpB, vqf->coeffs.accLpA);

    vqf->coeffs.biasP0 = (vqf->params.biasSigmaInit*100.0f)*(vqf->params.biasSigmaInit*100.0f);
    vqf->coeffs.biasV = (0.1f*100.0f)*(0.1f*100.0f)*accTs/vqf->params.biasForgettingTime;
    pMotion = (vqf->params.biasSigmaMotion*100.0f)*(vqf->params.biasSigmaMotion*100.0f);
    vqf->coeffs.biasMotionW = pMotion*pMotion/vqf->coeffs.biasV + pMotion;
    vqf->coeffs.biasVerticalW = vqf->coeffs.biasMotionW / fmaxf(vqf->params.biasVerticalForgettingFactor, 1e-10f);
    pRest = (vqf->params.biasSigmaRest*100.0f)*(vqf->params.biasSigmaRest*100.0f);
    vqf->coeffs.biasRestW = pRest*pRest/vqf->coeffs.biasV + pRest;

    VQF9D_filter_coeffs(vqf->params.restFilterTau, gyrTs, vqf->coeffs.restGyrLpB, vqf->coeffs.restGyrLpA);
    VQF9D_filter_coeffs(vqf->params.restFilterTau, accTs, vqf->coeffs.restAccLpB, vqf->coeffs.restAccLpA);
    if (vqf->params.magCurrentTau > 0.0f) {
        VQF9D_filter_coeffs(vqf->params.magCurrentTau, magTs,
                            vqf->coeffs.magNormDipLpB, vqf->coeffs.magNormDipLpA);
    }

    VQF9D_Reset(vqf);
    return true;
}

void VQF9D_UpdateGyr(VQF9D *vqf, const float gyr[3])
{
    float gyrLp[3];
    float gyrNoBias[3];
    float gyrNorm;
    float angle;

    if (vqf == NULL || gyr == NULL) return;

    if (vqf->params.restBiasEstEnabled) {
        float dev[3];
        float squaredDeviation;
        float biasClip = vqf->params.biasClip * M_PI / 180.0f;
        float maxAbs;

        VQF9D_filter_vec(gyr, 3U, vqf->params.restFilterTau, vqf->coeffs.gyrTs, vqf->coeffs.restGyrLpB, vqf->coeffs.restGyrLpA, &vqf->restGyrLpState, gyrLp);
        dev[0]=gyr[0]-gyrLp[0]; dev[1]=gyr[1]-gyrLp[1]; dev[2]=gyr[2]-gyrLp[2];
        squaredDeviation = dev[0]*dev[0] + dev[1]*dev[1] + dev[2]*dev[2];
        maxAbs = fmaxf(fabsf(gyrLp[0]), fmaxf(fabsf(gyrLp[1]), fabsf(gyrLp[2])));
        if (squaredDeviation >= (vqf->params.restThGyr*M_PI/180.0f)*(vqf->params.restThGyr*M_PI/180.0f) || maxAbs > biasClip) {
            vqf->restT = 0.0f;
            vqf->restDetected = false;
        }
        memcpy(vqf->restLastGyrLp, gyrLp, sizeof(gyrLp));
        vqf->restLastSquaredDeviations[0] = squaredDeviation;
    }

    gyrNoBias[0] = gyr[0] - vqf->bias[0];
    gyrNoBias[1] = gyr[1] - vqf->bias[1];
    gyrNoBias[2] = gyr[2] - vqf->bias[2];
    gyrNorm = Norm3(gyrNoBias);
    angle = gyrNorm * vqf->coeffs.gyrTs;

    if (gyrNorm > VQF9D_EPS) {
        float step[4];
        float qNew[4];
        float c = cosf(0.5f*angle);
        float s = sinf(0.5f*angle)/gyrNorm;
        step[0]=c; step[1]=s*gyrNoBias[0]; step[2]=s*gyrNoBias[1]; step[3]=s*gyrNoBias[2];
        QuatMul(vqf->gyrQuat, step, qNew);
        memcpy(vqf->gyrQuat, qNew, sizeof(qNew));
        NormalizeQuat(vqf->gyrQuat);
    }
}

void VQF9D_UpdateAcc(VQF9D *vqf, const float acc[3])
{
    float accNormSq;
    float accEarth[3];

    if (vqf == NULL || acc == NULL) return;

    accNormSq = acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2];
    if (accNormSq <= VQF9D_EPS) return;

    if (vqf->params.restBiasEstEnabled) {
        float accLp[3];
        float dev[3];
        float squaredDeviation;
        VQF9D_filter_vec(acc, 3U, vqf->params.restFilterTau, vqf->coeffs.accTs, vqf->coeffs.restAccLpB, vqf->coeffs.restAccLpA, &vqf->restAccLpState, accLp);
        dev[0]=acc[0]-accLp[0]; dev[1]=acc[1]-accLp[1]; dev[2]=acc[2]-accLp[2];
        squaredDeviation = dev[0]*dev[0] + dev[1]*dev[1] + dev[2]*dev[2];
        if (squaredDeviation >= vqf->params.restThAcc*vqf->params.restThAcc) {
            vqf->restT = 0.0f;
            vqf->restDetected = false;
        } else {
            vqf->restT += vqf->coeffs.accTs;
            if (vqf->restT >= vqf->params.restMinT) vqf->restDetected = true;
        }
        memcpy(vqf->restLastAccLp, accLp, sizeof(accLp));
        vqf->restLastSquaredDeviations[1] = squaredDeviation;
    }

    quatRotate(vqf->gyrQuat, acc, accEarth);
    VQF9D_filter_vec(accEarth, 3U, vqf->params.tauAcc, vqf->coeffs.accTs, vqf->coeffs.accLpB, vqf->coeffs.accLpA, &vqf->accLpState, vqf->lastAccLp);
    quatRotate(vqf->accQuat, vqf->lastAccLp, accEarth);
    Normalize3(accEarth);

    {
        float qwArg = 0.5f*(accEarth[2] + 1.0f);
        float qw;
        float accCorrQuat[4];
        float qNew[4];
        if (qwArg < 0.0f) qwArg = 0.0f;
        qw = sqrtf(qwArg);
        if (qw > 1e-6f) {
            accCorrQuat[0] = qw;
            accCorrQuat[1] = 0.5f*accEarth[1]/qw;
            accCorrQuat[2] = -0.5f*accEarth[0]/qw;
            accCorrQuat[3] = 0.0f;
        } else {
            accCorrQuat[0]=0.0f; accCorrQuat[1]=1.0f; accCorrQuat[2]=0.0f; accCorrQuat[3]=0.0f;
        }
        QuatMul(accCorrQuat, vqf->accQuat, qNew);
        memcpy(vqf->accQuat, qNew, sizeof(qNew));
        NormalizeQuat(vqf->accQuat);
        vqf->lastAccCorrAngularRate = acosf(ClampF(accEarth[2], -1.0f, 1.0f))/vqf->coeffs.accTs;
    }

    if (vqf->params.motionBiasEstEnabled || vqf->params.restBiasEstEnabled) {
        float q6D[4];
        float R[3][3];
        float Rlp[3][3];
        float biasLpRaw[2];
        float biasLp[2];

        VQF9D_GetQuat6D(vqf, q6D);
        QuatToMatrix(q6D, R);
        biasLpRaw[0] = R[0][0]*vqf->bias[0] + R[0][1]*vqf->bias[1] + R[0][2]*vqf->bias[2];
        biasLpRaw[1] = R[1][0]*vqf->bias[0] + R[1][1]*vqf->bias[1] + R[1][2]*vqf->bias[2];
        VQF9D_filter_vec(&R[0][0], 9U, vqf->params.tauAcc, vqf->coeffs.accTs, vqf->coeffs.accLpB, vqf->coeffs.accLpA, &vqf->motionBiasEstRLpState, &Rlp[0][0]);
        VQF9D_filter_vec(biasLpRaw, 2U, vqf->params.tauAcc, vqf->coeffs.accTs, vqf->coeffs.accLpB, vqf->coeffs.accLpA, &vqf->motionBiasEstBiasLpState, biasLp);
        VQF9D_bias_update(vqf, accEarth, Rlp, biasLp);
    }
}
void VQF9D_UpdateMag(VQF9D *vqf, const float mag[3])
{
    float q6D[4];
    float magEarth[3];
    float magNorm;
    float k;

    if (vqf == NULL || mag == NULL) return;
    if (mag[0] == 0.0f && mag[1] == 0.0f && mag[2] == 0.0f) return;

    VQF9D_GetQuat6D(vqf, q6D);
    quatRotate(q6D, mag, magEarth);
    magNorm = Norm3(magEarth);
    if (!(magNorm > VQF9D_EPS)) return;

    if (vqf->params.magDistRejectionEnabled) {
        vqf->magNormDip[0] = magNorm;
        vqf->magNormDip[1] = -asinf(ClampF(magEarth[2] / magNorm,
                                                      -1.0f, 1.0f));
        if (vqf->params.magCurrentTau > 0.0f) {
            /* Input and output can alias; VQF9D_filter_vec handles this. */
            VQF9D_filter_vec(vqf->magNormDip, 2U,
                             vqf->params.magCurrentTau, vqf->coeffs.magTs,
                             vqf->coeffs.magNormDipLpB,
                             vqf->coeffs.magNormDipLpA,
                             &vqf->magNormDipLpState, vqf->magNormDip);
        }

        /* Reference field: compare magnitude and inclination (dip). */
        if (fabsf(vqf->magNormDip[0] - vqf->magRefNorm) <
                vqf->params.magNormTh * vqf->magRefNorm &&
            fabsf(vqf->magNormDip[1] - vqf->magRefDip) <
                vqf->params.magDipTh * (M_PI / 180.0f)) {
            vqf->magUndisturbedT += vqf->coeffs.magTs;
            if (vqf->magUndisturbedT >= vqf->params.magMinUndisturbedTime) {
                vqf->magDistDetected = false;
                vqf->magRefNorm += vqf->coeffs.kMagRef *
                                   (vqf->magNormDip[0] - vqf->magRefNorm);
                vqf->magRefDip += vqf->coeffs.kMagRef *
                                  (vqf->magNormDip[1] - vqf->magRefDip);
            }
        } else {
            vqf->magUndisturbedT = 0.0f;
            vqf->magDistDetected = true;
        }

        /* Adopt a new reference field after sustained movement in it. */
        if (fabsf(vqf->magNormDip[0] - vqf->magCandidateNorm) <
                vqf->params.magNormTh * vqf->magCandidateNorm &&
            fabsf(vqf->magNormDip[1] - vqf->magCandidateDip) <
                vqf->params.magDipTh * (M_PI / 180.0f)) {
            if (Norm3(vqf->restLastGyrLp) >=
                    vqf->params.magNewMinGyr * (M_PI / 180.0f)) {
                vqf->magCandidateT += vqf->coeffs.magTs;
            }
            vqf->magCandidateNorm += vqf->coeffs.kMagRef *
                (vqf->magNormDip[0] - vqf->magCandidateNorm);
            vqf->magCandidateDip += vqf->coeffs.kMagRef *
                (vqf->magNormDip[1] - vqf->magCandidateDip);
            if (vqf->magDistDetected &&
                (vqf->magCandidateT >= vqf->params.magNewTime ||
                 (vqf->magRefNorm == 0.0f &&
                  vqf->magCandidateT >= vqf->params.magNewFirstTime))) {
                vqf->magRefNorm = vqf->magCandidateNorm;
                vqf->magRefDip = vqf->magCandidateDip;
                vqf->magDistDetected = false;
                vqf->magUndisturbedT = vqf->params.magMinUndisturbedTime;
            }
        } else {
            vqf->magCandidateT = 0.0f;
            vqf->magCandidateNorm = vqf->magNormDip[0];
            vqf->magCandidateDip = vqf->magNormDip[1];
        }
    }

    /* Horizontal-field heading disagreement. Magnetic north defines +Y. */
    vqf->lastMagDisAngle = atan2f(magEarth[0], magEarth[1]) - vqf->delta;
    vqf->lastMagDisAngle = WrapPi(vqf->lastMagDisAngle);
    k = vqf->coeffs.kMag;
    if (vqf->params.magDistRejectionEnabled) {
        if (vqf->magDistDetected) {
            if (vqf->magRejectT <= vqf->params.magMaxRejectionTime) {
                vqf->magRejectT += vqf->coeffs.magTs;
                k = 0.0f;
            } else {
                k /= vqf->params.magRejectionFactor;
            }
        } else {
            vqf->magRejectT = fmaxf(vqf->magRejectT -
                vqf->params.magRejectionFactor * vqf->coeffs.magTs, 0.0f);
        }
    }

    if (vqf->kMagInit != 0.0f) {
        if (k < vqf->kMagInit) k = vqf->kMagInit;
        vqf->kMagInit = vqf->kMagInit / (vqf->kMagInit + 1.0f);
        if (vqf->kMagInit * vqf->params.tauMag < vqf->coeffs.magTs)
            vqf->kMagInit = 0.0f;
    }

    vqf->delta += k * vqf->lastMagDisAngle;
    vqf->lastMagCorrAngularRate = k * vqf->lastMagDisAngle / vqf->coeffs.magTs;
    vqf->delta = WrapPi(vqf->delta);
}

void VQF9D_Update(VQF9D *vqf, const float gyr[3], const float acc[3], const float mag[3])
{
    VQF9D_UpdateGyr(vqf, gyr);
    VQF9D_UpdateAcc(vqf, acc);
		if (mag != NULL) VQF9D_UpdateMag(vqf, mag);
}

void VQF9D_GetQuat3D(const VQF9D *vqf, float q[4])
{
    if (vqf == NULL || q == NULL) return;
    memcpy(q, vqf->gyrQuat, 4U*sizeof(float));
}

void VQF9D_GetQuat6D(const VQF9D *vqf, float q[4])
{
    if (vqf == NULL || q == NULL) return;
    QuatMul(vqf->accQuat, vqf->gyrQuat, q);
}
void VQF9D_GetQuat9D(const VQF9D *vqf, float q[4])
{
    float q6D[4];
    if (vqf == NULL || q == NULL) return;
    VQF9D_GetQuat6D(vqf, q6D);
    quatApplyDelta(q6D, vqf->delta, q);
}
float VQF9D_GetDelta(const VQF9D *vqf)
{
    return (vqf != NULL) ? vqf->delta : 0.0f;
}

void VQF9D_GetCoefficients(const VQF9D *vqf, VQF9D_Coeffs *coeff)
{
    if (vqf == NULL || coeff == NULL) return;
    *coeff = vqf->coeffs;
}
void VQF9D_GetBiasEstimate(const VQF9D *vqf, float bias[3], float *sigma)
{
    if (vqf == NULL) return;
    if (bias != NULL) memcpy(bias, vqf->bias, 3U*sizeof(float));
    if (sigma != NULL) {
        float row0 = fabsf(vqf->biasP[0][0]) + fabsf(vqf->biasP[0][1]) + fabsf(vqf->biasP[0][2]);
        float row1 = fabsf(vqf->biasP[1][0]) + fabsf(vqf->biasP[1][1]) + fabsf(vqf->biasP[1][2]);
        float row2 = fabsf(vqf->biasP[2][0]) + fabsf(vqf->biasP[2][1]) + fabsf(vqf->biasP[2][2]);
        float Pmax = fmaxf(row0, fmaxf(row1, row2));
        if (Pmax > vqf->coeffs.biasP0) Pmax = vqf->coeffs.biasP0;
        *sigma = sqrtf(Pmax) * M_PI / (100.0f*180.0f);
    }
}

bool VQF9D_GetRestDetected(const VQF9D *vqf)
{
    if (vqf == NULL) return false;
    return vqf->restDetected;
}
bool VQF9D_GetMagDistDetected(const VQF9D *vqf)
{
    return (vqf != NULL) ? vqf->magDistDetected : false;
}