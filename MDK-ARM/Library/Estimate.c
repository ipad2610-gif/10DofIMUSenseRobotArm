//=============================================================================================
// ESTIMATE.c

#include "Estimate.h"
#include <math.h>
#include "utilzfunc.h"

static uint8_t PrincipalAxis3(const float C[3][3], float *axis, float *lambda)
{
	// Find axis based on eigenvalue of covariance matrix C
	float trace = C[0][0] + C[1][1] + C[2][2];

	if (trace < U1_EPS) return 0U;

	float v[3];

	if ((C[0][0] >= C[1][1]) && (C[0][0] >= C[2][2]))
	{
		v[0] = 1.0f;
		v[1] = 0.0f;
		v[2] = 0.0f;
	}
	else if (C[1][1] >= C[2][2])
	{
		v[0] = 0.0f;
		v[1] = 1.0f;
		v[2] = 0.0f;
	}
	else
	{
		v[0] = 0.0f;
		v[1] = 0.0f;
		v[2] = 1.0f;
	}

	for (uint8_t iteration = 0U; iteration < U1_POWER_ITERATIONS; iteration++)
	{
		float temp[3];

		Mat3Vec(C, v, temp);

		if (!Normalize3(temp)) return 0U;

		v[0] = temp[0];
		v[1] = temp[1];
		v[2] = temp[2];
	}

	float Cv[3];

	Mat3Vec(C, v, Cv);

	*lambda = Dot3(v, Cv);

	axis[0] = v[0];
	axis[1] = v[1];
	axis[2] = v[2];

	return 1U;
}

void InitEstimator(Estimator *est)
{
	est->qrel_zero[0] = 0.578996837f; est->qrel_zero[1] = 0.379549712f;
	est->qrel_zero[2] = 0.4172104f; est->qrel_zero[3] = 0.588761687f;
	est->invSampleFreq = 0.01f;
	est->q1_pred = 0.0f, est->q2_pred = 0.0f;
	est->zero_valid = 0U;
	est->zero_wait = 0U;
//	
	est->j1[0] = 0.003535f;
	est->j1[1] = 0.999936f;
	est->j1[2] = -0.041385f;
//	est->j1[0] = 1.0;
//	est->j1[1] = 0.0;
//	est->j1[2] = 0.0f;
//////	
//	est->j2[0] = 0.0f;
//	est->j2[1] = 1.0f;
//	est->j2[2] = 0.0f;
	
	est->j2[0] = 0.9993875f;
	est->j2[1] = -0.02954594f;
	est->j2[2] = -0.01875373f;
	
	
//	est->qrel_zero[0] = 0.525253236f;
//	est->qrel_zero[1] = 0.197833881f;
//	est->qrel_zero[2] = 0.364301056f;
//	est->qrel_zero[3] = 0.743139088f;
	
	Cross3(est->j1,est->j2,est->j12);
	Normalize3(est->j12);
	
}
void EstimatorSetZero(Estimator *est,const float *quat1, const float *quat2)
{
		RelativeQuat(quat1, quat2, est->qrel_zero);
		est->quat2_zero[0] = quat2[0]; est->quat2_zero[1] = quat2[1];
		est->quat2_zero[2] = quat2[2]; est->quat2_zero[3] = quat2[3];
		est->angle_valid = 1U;
		est->q1_pred = 0.0f;
		est->q2_pred = 0.0f;
		est->floating_angle = 0.0f;	
}
void ComputeAngles(Estimator *est, float *quat1, float *quat2)
{
		est->angle_valid = 0U;
    // --------------------------------------------
    // 1. Relative rotation from zero pose
    // --------------------------------------------
    float qrel[4], qzero_inv[4], qdelta[4];
    float R[3][3];
	
    RelativeQuat(quat1, quat2, qrel);
//			RelativeQuat(quat1, quat2, qdelta);
    RelativeQuat(est->qrel_zero, qrel, qdelta);
	
    QuatToMatrix(qdelta, R);

    // --------------------------------------------
    // 2. Three rotation axes
    // r1 = bending
    // r2 = floating axis
    // r3 = twisting
    // --------------------------------------------
    float r1[3], r2[3], r3[3];

    for (int i = 0; i < 3; i++)
    {
        r1[i] = est->j1[i];
				r2[i] = est->j12[i];
        r3[i] = est->j2[i];
    }

    Normalize3(r1);
		Normalize3(r2);
    Normalize3(r3);
    // --------------------------------------------
    // 3. Theorem 5: Calculate middle angle
    // a*cos(qf) + b*sin(qf) = c
    // --------------------------------------------
    float cr[3], Rr3[3];

    Cross3(r2, r3, cr);
    Mat3Vec(R, r3, Rr3);
		
    float a = Dot3(r1, r3) - Dot3(r1, r2)*Dot3(r2, r3);
    float b = Dot3(r1, cr);
    float c = Dot3(r1, Rr3) - Dot3(r1, r2)*Dot3(r2, r3);
    float disc = a*a + b*b - c*c;

    // Numerical tolerance
    if (disc < -1e-5f) return;
    if (disc < 0.0f) disc = 0.0f;

    float phi = atan2f(b, a);
    float delta = atan2f(sqrtf(disc), c);

    float qf_a = WrapPi(phi + delta);
    float qf_b = WrapPi(phi - delta);

    // Select the solution closest to zero
    float qf = (fabsf(qf_a) <= fabsf(qf_b))? qf_a : qf_b;

    // --------------------------------------------
    // 4. Calculate q1 (bending)
    // v1 = Rot(r2, qf) * r3
    // w1 = R * r3
    // --------------------------------------------
    float v1[3], w1[3], cross1[3];

    RotateAxis(r2, qf, r3, v1);
    Mat3Vec(R, r3, w1);

    Cross3(r1, v1, cross1);
    float y1 = Dot3(w1, cross1);
    float x1 = Dot3(v1, w1) - Dot3(v1, r1)*Dot3(w1, r1);

    // --------------------------------------------
    // 5. Calculate q2 (twisting)
    // v3 = Rot(r2, -qf) * r1
    // w3 = R^T * r1
    // --------------------------------------------
    float v3[3], w3[3], cross3[3];

    RotateAxis(r2, -qf, r1, v3);
    Mat3TVec(R, r1, w3);

    Cross3(r3, v3, cross3);
    float y3 = Dot3(w3, cross3);
    float x3 = Dot3(v3, w3)- Dot3(v3, r3)*Dot3(w3, r3);

    if ((x1*x1 + y1*y1 < 1e-10f) ||(x3*x3 + y3*y3 < 1e-10f)) return;

    est->q1_pred = atan2f(y1, x1);
    est->q2_pred = -atan2f(y3, x3);
		est->q2_pred = unWrap(est->q2_pred);
    est->floating_angle = qf* RAD2DEG;
    est->bending_angle = est->q1_pred * RAD2DEG;
    est->twist_angle = -est->q2_pred * RAD2DEG;
    est->angle_valid = 1U;
}

void ComputeAngles2Axis(Estimator *est, float *quat1, float *quat2)
{
    est->angle_valid = 0U;

    float qrel[4], qdelta[4], R[3][3];
    RelativeQuat(quat1, quat2, qrel);
    RelativeQuat(est->qrel_zero, qrel, qdelta);
    QuatToMatrix(qdelta, R);

    float r4[3], r5[3], w4[3], w5[3], cross4[3], cross5[3];
    for (uint8_t i = 0; i < 3; i++) { r4[i] = est->j1[i]; r5[i] = est->j2[i]; }
    Normalize3(r4);
    Normalize3(r5);

    Mat3Vec(R, r5, w4);
    Mat3TVec(R, r4, w5);
    Cross3(r4, r5, cross4);
    Cross3(r5, r4, cross5);

    float d = Dot3(r4, r5);

    float y4 = Dot3(w4, cross4);
    float x4 = Dot3(r5, w4) - d*Dot3(w4, r4);

    float y5 = Dot3(w5, cross5);
    float x5 = Dot3(r4, w5) - d*Dot3(w5, r5);

    est->q1_pred = atan2f(y4, x4);
    est->q2_pred = -atan2f(y5, x5);

    est->bending_angle = est->q1_pred * RAD2DEG;
    est->twist_angle = -est->q2_pred * RAD2DEG;
    est->floating_angle = 0.0f;
    est->angle_valid = 1U;
}

void InitCalibProcess(CalibProcess *calib)
{
	calib->dt = 0.01f;
	ResetJointAxis1(calib);
	ResetJointAxis2(calib);
}

void ResetJointAxis1(CalibProcess *calib)
{
	calib->u1_sample_count = 0U;

	calib->u1_mean[0] = 0.0f;
	calib->u1_mean[1] = 0.0f;
	calib->u1_mean[2] = 0.0f;

	for (uint8_t i = 0U; i < 3U; i++)
	{
		for (uint8_t j = 0U; j < 3U; j++)
		{
			calib->u1_M2[i][j] = 0.0f;
		}
	}

	calib->u1[0] = 0.0f;
	calib->u1[1] = 0.0f;
	calib->u1[2] = 0.0f;

	calib->u1_confidence = 0.0f;
	calib->u1_valid = 0U;
	calib->u1_locked = 0U;
	calib->u1_compute_counter = 0U;
}

void UpdateJointAxis1(CalibProcess *calib, const float *gyro)
{
	// Builf Welford covariance
	if (calib->u1_locked) return;

	float gyro_mag = Norm3(gyro);

	if (gyro_mag < U1_MIN_GYRO_RAD_S) return;
	
	// remove gyro bias
	calib->u1_sample_count++;

	float n = (float)calib->u1_sample_count;

	float delta[3];
	float delta2[3];

	delta[0] = gyro[0] - calib->u1_mean[0];
	delta[1] = gyro[1] - calib->u1_mean[1];
	delta[2] = gyro[2] - calib->u1_mean[2];

	calib->u1_mean[0] += delta[0] / n;
	calib->u1_mean[1] += delta[1] / n;
	calib->u1_mean[2] += delta[2] / n;

	delta2[0] = gyro[0] - calib->u1_mean[0];
	delta2[1] = gyro[1] - calib->u1_mean[1];
	delta2[2] = gyro[2] - calib->u1_mean[2];
	// Compute Covarian Matrix of gyro to see which direction gyro distribute the most
	// Welford update
	for (uint8_t i = 0U; i < 3U; i++)
	{
		for (uint8_t j = 0U; j < 3U; j++)
		{
			calib->u1_M2[i][j] += delta[i] * delta2[j];
		}
	}
}

uint8_t ComputeJointAxis1(CalibProcess *calib)
{
	if (calib->u1_sample_count < U1_MIN_SAMPLES) return 0U;

	float inv = 1.0f / (float)(calib->u1_sample_count - 1U);
	float C[3][3];

	for (uint8_t i = 0U; i < 3U; i++)
	{
		for (uint8_t j = 0U; j < 3U; j++)
		{
			C[i][j] = calib->u1_M2[i][j] * inv;
		}
	}

	float trace = C[0][0] + C[1][1] + C[2][2];

	if (trace < U1_EPS)
	{
		calib->u1_valid = 0U;
		return 0U;
	}

	float v[3];

	if (calib->u1_valid)
	{
		v[0] = calib->u1[0];
		v[1] = calib->u1[1];
		v[2] = calib->u1[2];
	}
	else
	{
		if ((C[0][0] >= C[1][1]) && (C[0][0] >= C[2][2]))
		{
			v[0] = 1.0f;
			v[1] = 0.0f;
			v[2] = 0.0f;
		}
		else if (C[1][1] >= C[2][2])
		{
			v[0] = 0.0f;
			v[1] = 1.0f;
			v[2] = 0.0f;
		}
		else
		{
			v[0] = 0.0f;
			v[1] = 0.0f;
			v[2] = 1.0f;
		}
	}

	for (uint8_t iteration = 0U; iteration < U1_POWER_ITERATIONS; iteration++)
	{
		float temp[3];

		Mat3Vec(C, v, temp);

		if (!Normalize3(temp))
		{
			calib->u1_valid = 0U;
			return 0U;
		}

		v[0] = temp[0];
		v[1] = temp[1];
		v[2] = temp[2];
	}

	if (calib->u1_valid)
	{
		if (Dot3(v, calib->u1) < 0.0f)
		{
			v[0] = -v[0];
			v[1] = -v[1];
			v[2] = -v[2];
		}
	}

	float Cv[3];

	Mat3Vec(C, v, Cv);

	float lambda1 = Dot3(v, Cv);

	calib->u1_confidence = lambda1 / trace;

	calib->u1[0] = v[0];
	calib->u1[1] = v[1];
	calib->u1[2] = v[2];

	calib->u1_valid = (calib->u1_confidence >= U1_CONFIDENCE_MIN);

	return calib->u1_valid;
}

void ResetJointAxis2(CalibProcess *calib)
{
	calib->u2_sample_count = 0U;

	calib->u2_mean[0] = 0.0f;
	calib->u2_mean[1] = 0.0f;
	calib->u2_mean[2] = 0.0f;

	for (uint8_t i = 0U; i < 3U; i++)
	{
		for (uint8_t j = 0U; j < 3U; j++)
		{
			calib->u2_M2[i][j] = 0.0f;
		}
	}

	calib->u2[0] = 0.0f;
	calib->u2[1] = 0.0f;
	calib->u2[2] = 0.0f;

	calib->u2_confidence = 0.0f;
	calib->u2_motion = 0.0f;

	calib->u2_valid = 0U;
	calib->u2_locked = 0U;
	calib->u2_compute_counter = 0U;
}

void UpdateJointAxis2(CalibProcess *calib, const float q1_dot, const float *gyro2)
{
	if (calib->u2_locked) return;
	
	float gyro2_mag = Norm3(gyro2);

	if (q1_dot > U2_Q1_STILL_RAD_S) return;
	if (gyro2_mag < U2_MIN_GYRO_RAD_S) return;

	calib->u2_sample_count++;

	float n = (float)calib->u2_sample_count;

	float delta[3];
	float delta2[3];

	delta[0] = gyro2[0] - calib->u2_mean[0];
	delta[1] = gyro2[1] - calib->u2_mean[1];
	delta[2] = gyro2[2] - calib->u2_mean[2];

	calib->u2_mean[0] += delta[0] / n;
	calib->u2_mean[1] += delta[1] / n;
	calib->u2_mean[2] += delta[2] / n;

	delta2[0] = gyro2[0] - calib->u2_mean[0];
	delta2[1] = gyro2[1] - calib->u2_mean[1];
	delta2[2] = gyro2[2] - calib->u2_mean[2];

	for (uint8_t i = 0U; i < 3U; i++)
	{
		for (uint8_t j = 0U; j < 3U; j++)
		{
			calib->u2_M2[i][j] += delta[i] * delta2[j];
		}
	}

	calib->u2_motion += gyro2_mag * calib->dt;
}
uint8_t ComputeJointAxis2(CalibProcess *calib)
{
	if (calib->u2_sample_count < U2_MIN_SAMPLES) return 0U;

	float inv = 1.0f / (float)(calib->u2_sample_count - 1U);
	float C[3][3];

	for (uint8_t i = 0U; i < 3U; i++)
	{
		for (uint8_t j = 0U; j < 3U; j++)
		{
			C[i][j] = calib->u2_M2[i][j] * inv;
		}
	}

	float trace = C[0][0] + C[1][1] + C[2][2];

	if (trace < U1_EPS)
	{
		calib->u2_valid = 0U;
		return 0U;
	}

	float axis_new[3];
	float lambda = 0.0f;

	if (!PrincipalAxis3(C, axis_new, &lambda))
	{
		calib->u2_valid = 0U;
		return 0U;
	}

	if (calib->u2_valid)
	{
		if (Dot3(axis_new, calib->u2) < 0.0f)
		{
			axis_new[0] = -axis_new[0];
			axis_new[1] = -axis_new[1];
			axis_new[2] = -axis_new[2];
		}
	}

	calib->u2[0] = axis_new[0];
	calib->u2[1] = axis_new[1];
	calib->u2[2] = axis_new[2];

	calib->u2_confidence = lambda / trace;

	calib->u2_valid = (calib->u2_confidence >= U2_CONFIDENCE_MIN) && (calib->u2_motion >= U2_MIN_MOTION_RAD);

	return calib->u2_valid;	
}