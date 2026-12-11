//=============================================================================================
#ifndef ESTIMATE_h
#define ESTIMATE_h
#include <math.h>
#include "stdbool.h"
#include "stdint.h"
//-------------------------------------------------------------------------------------------
// Definitions
#define sampleFreqDef   100.0f          // sample frequency in Hz
#define RAD2DEG 				57.2957795f
#define DEG2RAD					0.0174533f
#define ALPHA2_DEG 	87.92f //88.19f
#define PHI_DEG     1.81f

#define SA 0.99934112f  	 // sin(alpha2)
#define CA 0.03629488f   // cos(alpha2)

#define ALPHA2_FC_HZ   1.0f
#define Q2KF_SIGMA_RATE       0.0035f
#define Q2KF_SIGMA_ACC        0.0175f

#define U1_MIN_GYRO_RAD_S       0.1f
#define U1_MIN_SAMPLES          100U
#define U1_CONFIDENCE_MIN       0.95f
#define U1_POWER_ITERATIONS     8U
#define U1_EPS                  1e-9f

#define U2_Q1_STILL_RAD_S          0.15f
#define U2_MIN_GYRO_RAD_S          0.10f
#define U2_MIN_SAMPLES             100U
#define U2_CONFIDENCE_MIN          0.95f
#define U2_MIN_MOTION_RAD          0.5f

typedef struct
{
	float twist_angle, bending_angle;
	float q1_pred, q2_pred;
	float qrel_zero[4], quat1_zero[4], quat2_zero[4];      // Quaternion relative at zero pose
	float floating_angle;    // rad
	uint8_t zero_valid;
	uint8_t angle_valid;
	float j1[3], j2[3], j12[3];
	float invSampleFreq;
	float axis_error;
	uint16_t zero_wait;
}Estimator;

typedef struct
{
	float dt;
	// Calib j10
	uint32_t u1_sample_count;
	float u1_mean[3];
	float u1_M2[3][3];
	float u1[3];
	float u1_confidence;
	uint8_t u1_valid;
	uint8_t u1_locked;
	uint8_t u1_compute_counter;
	// Calib j20
	float u2[3];
	float u2_mean[3];
	float u2_M2[3][3];
	float u2_confidence;
	float u2_motion;
	uint8_t u2_valid;
	uint8_t u2_locked;
	uint8_t u2_compute_counter;
	uint32_t u2_sample_count;
}CalibProcess;

void InitEstimator(Estimator *est);
void EstimatorSetZero(Estimator *est,const float *quat1, const float *quat2);
void ComputeAngles(Estimator *est, float *quat1, float *quat2);
void ComputeAngles2Axis(Estimator *est, float *quat1, float *quat2);

void InitCalibProcess(CalibProcess *calib);

void ResetJointAxis1(CalibProcess *calib);
void UpdateJointAxis1(CalibProcess *calib, const float *gyro);
uint8_t ComputeJointAxis1(CalibProcess *calib); 

void ResetJointAxis2(CalibProcess *calib);
void UpdateJointAxis2(CalibProcess *calib, const float q1_dot, const float *gyro2);
uint8_t ComputeJointAxis2(CalibProcess *calib);

#endif /*ESTIMATE_H*/

