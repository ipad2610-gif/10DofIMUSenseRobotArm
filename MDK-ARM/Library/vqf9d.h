#ifndef VQF9D_H
#define VQF9D_H

/*
 * Embedded C (C99), single-precision adaptation of full VQF (3D/6D/9D).
 * Based on Daniel Laidig and Thomas Seel, VQF (MIT license).
 * https://github.com/dlaidig/vqf
 *
 * Input gyro: rad/s; acc: m/s^2; mag: arbitrary calibrated field units.
 * Each input is [x,y,z], using the SAME right-handed sensor frame.
 * Output quaternion: [w,x,y,z], rotates vectors sensor -> earth frame.
 * VQF 6D frame has arbitrary yaw. VQF 9D earth frame uses z-up,
 * magnetically referenced horizontal heading (ENU when axes are aligned).
 * Call UpdateGyr/UpdateAcc/UpdateMag at their respective sample periods,
 * or Update() if all three samples arrive at the configured rates together.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VQF9D_MAX_FILTER_DIM 9U

typedef struct {
    float tauAcc;
    float tauMag;
    bool motionBiasEstEnabled;
    bool restBiasEstEnabled;
    bool magDistRejectionEnabled;
    float biasSigmaInit;
    float biasForgettingTime;
    float biasClip;
    float biasSigmaMotion;
    float biasVerticalForgettingFactor;
    float biasSigmaRest;
    float restMinT;
    float restFilterTau;
    float restThGyr;
    float restThAcc;
    float magCurrentTau;
    float magRefTau;
    float magNormTh;
    float magDipTh;
    float magNewTime;
    float magNewFirstTime;
    float magNewMinGyr;
    float magMinUndisturbedTime;
    float magMaxRejectionTime;
    float magRejectionFactor;
} VQF9D_Params;

typedef struct {
    bool initialized;
    uint32_t count;
    float sum[VQF9D_MAX_FILTER_DIM];
    float z1[VQF9D_MAX_FILTER_DIM];
    float z2[VQF9D_MAX_FILTER_DIM];
} VQF9D_FilterState;

typedef struct {
    float gyrTs, accTs, magTs;
    float accLpB[3], accLpA[2];
    float biasP0, biasV, biasMotionW, biasVerticalW, biasRestW;
    float restGyrLpB[3], restGyrLpA[2];
    float restAccLpB[3], restAccLpA[2];
    float kMag, kMagRef;
    float magNormDipLpB[3], magNormDipLpA[2];
} VQF9D_Coeffs;

typedef struct {
    VQF9D_Params params;
    VQF9D_Coeffs coeffs;

    float gyrQuat[4];
    float accQuat[4];
    float delta;  /* magnetometer yaw correction, rad (scalar, not quaternion) */

    float lastAccLp[3];
    VQF9D_FilterState accLpState;
    float lastAccCorrAngularRate;

    float kMagInit;
    float lastMagDisAngle;
    float lastMagCorrAngularRate;
    float magRefNorm, magRefDip;
    float magUndisturbedT, magRejectT;
    float magCandidateNorm, magCandidateDip, magCandidateT;
    float magNormDip[2];
    VQF9D_FilterState magNormDipLpState;

    float bias[3];
    float biasP[3][3];
    VQF9D_FilterState motionBiasEstRLpState;
    VQF9D_FilterState motionBiasEstBiasLpState;

    bool restDetected;
    bool magDistDetected;
    float restLastSquaredDeviations[2];
    float restT;
    float restLastGyrLp[3];
    VQF9D_FilterState restGyrLpState;
    float restLastAccLp[3];
    VQF9D_FilterState restAccLpState;
} VQF9D;

void VQF9D_GetDefaultParams(VQF9D_Params *params);
bool VQF9D_Init(VQF9D *vqf, float gyrTs, float accTs, float magTs,
                const VQF9D_Params *params);
void VQF9D_Reset(VQF9D *vqf);
void VQF9D_GetCoefficients(const VQF9D *vqf, VQF9D_Coeffs *coeff);

void VQF9D_UpdateGyr(VQF9D *vqf, const float gyr[3]);
void VQF9D_UpdateAcc(VQF9D *vqf, const float acc[3]);
void VQF9D_UpdateMag(VQF9D *vqf, const float mag[3]);
void VQF9D_Update(VQF9D *vqf, const float gyr[3], const float acc[3],
                  const float mag[3]);  /* mag == NULL: 6D only */

void VQF9D_GetQuat3D(const VQF9D *vqf, float q[4]);
void VQF9D_GetQuat6D(const VQF9D *vqf, float q[4]);
void VQF9D_GetQuat9D(const VQF9D *vqf, float q[4]);
float VQF9D_GetDelta(const VQF9D *vqf);  /* radians */
void VQF9D_GetBiasEstimate(const VQF9D *vqf, float bias[3], float *sigma);
bool VQF9D_GetRestDetected(const VQF9D *vqf);
bool VQF9D_GetMagDistDetected(const VQF9D *vqf);

#ifdef __cplusplus
}
#endif

#endif /* VQF9D_H */
