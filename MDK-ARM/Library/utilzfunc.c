#include "utilzfunc.h"
#include "math.h"


float ClampF(float x, float xmin, float xmax)
{
    if (x < xmin) return xmin;
    if (x > xmax) return xmax;
    return x;
}

float WrapPi(float angle)
{
	while (angle > M_PI) angle -= 2.0f*M_PI;
	while (angle < -M_PI) angle += 2.0f*M_PI;

	return angle;
}
float unWrap(float angle)
{
		static double last_angle = 0.0;
		static double num_shifts = 0.0;
		static int is_first_run = 1;

		if (is_first_run) {
				last_angle = angle;
				is_first_run = 0;
				return angle;
		}

		double diff = angle - last_angle;
		if (diff < -M_PI) {
				num_shifts += 1.0; 
		} 
		else if (diff > M_PI) {
				num_shifts -= 1.0; 
		}
		last_angle = angle;
		return angle + num_shifts * 2.0 * M_PI;
}
float Norm3(const float *v)
{
	return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

float Dot3(const float *a, const float *b)
{
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

uint8_t Normalize3(float *v)
{
	float norm = Norm3(v);

	if (norm < 1e-3f) return 0U;

	v[0] /= norm;
	v[1] /= norm;
	v[2] /= norm;

	return 1U;
}

void Cross3(const float *a, const float *b, float *c)
{
    c[0] = a[1]*b[2] - a[2]*b[1];
    c[1] = a[2]*b[0] - a[0]*b[2];
    c[2] = a[0]*b[1] - a[1]*b[0];
}

void RotateAxis(const float *axis, float angle, const float *v,float *out)
{
    float c = cosf(angle);
    float s = sinf(angle);

    float axv[3];
    Cross3(axis, v, axv);

    float d = Dot3(axis, v);
    float k = (1.0f - c)*d;

    out[0] = c*v[0] + s*axv[0] + k*axis[0];
    out[1] = c*v[1] + s*axv[1] + k*axis[1];
    out[2] = c*v[2] + s*axv[2] + k*axis[2];
}

void Mat3Vec(const float A[3][3], const float *x, float *y)
{
	// y = A*x
	y[0] = A[0][0]*x[0] + A[0][1]*x[1] + A[0][2]*x[2];
	y[1] = A[1][0]*x[0] + A[1][1]*x[1] + A[1][2]*x[2];
	y[2] = A[2][0]*x[0] + A[2][1]*x[1] + A[2][2]*x[2];
}

void Mat3TVec(const float A[3][3], const float *x, float *y)
{
  // y = A^T*x
	y[0] = A[0][0]*x[0] + A[1][0]*x[1] + A[2][0]*x[2];
	y[1] = A[0][1]*x[0] + A[1][1]*x[1] + A[2][1]*x[2];
	y[2] = A[0][2]*x[0] + A[1][2]*x[1] + A[2][2]*x[2];
}

void Mat3MulTransB(const float A[3][3], const float B[3][3], float C[3][3])
{
    for (uint8_t i = 0U; i < 3U; i++)
    {
        for (uint8_t j = 0U; j < 3U; j++)
        {
            C[i][j] = A[i][0]*B[j][0] + A[i][1]*B[j][1] + A[i][2]*B[j][2];
        }
    }
}
void Mat3Mul(const float *A, const float *B, float *C)
{
		unsigned int r, c, k;
    for (r = 0; r < 3U; ++r) {
        for (c = 0; c < 3U; ++c) {
            float sum = 0.0f;
            for (k = 0; k < 3U; ++k) sum += A[3*(r)+(k)] * B[3*(k)+(c)];
            C[3*(r)+(c)] = sum;
        }
    }
}
void Mat3Transpose(const float *A, float *AT)
{
		AT[3*(0)+(0)] = A[3*(0)+(0)]; AT[3*(0)+(1)] = A[3*(1)+(0)]; AT[3*(0)+(2)] = A[3*(2)+(0)];
		AT[3*(1)+(0)] = A[3*(0)+(1)]; AT[3*(1)+(1)] = A[3*(1)+(1)]; AT[3*(1)+(2)] = A[3*(2)+(1)];
		AT[3*(2)+(0)] = A[3*(0)+(2)]; AT[3*(2)+(1)] = A[3*(1)+(2)]; AT[3*(2)+(2)] = A[3*(2)+(2)];
}
bool Mat3Inv(const float *A, float *invA)
{
		float C00 = A[3*(1)+(1)]*A[3*(2)+(2)] - A[3*(1)+(2)]*A[3*(2)+(1)];
		float C01 = A[3*(1)+(2)]*A[3*(2)+(0)] - A[3*(1)+(0)]*A[3*(2)+(2)];
		float C02 = A[3*(1)+(0)]*A[3*(2)+(1)] - A[3*(1)+(1)]*A[3*(2)+(0)];
		float C10 = A[3*(0)+(2)]*A[3*(2)+(1)] - A[3*(0)+(1)]*A[3*(2)+(2)];
		float C11 = A[3*(0)+(0)]*A[3*(2)+(2)] - A[3*(0)+(2)]*A[3*(2)+(0)];
		float C12 = A[3*(0)+(1)]*A[3*(2)+(0)] - A[3*(0)+(0)]*A[3*(2)+(1)];
		float C20 = A[3*(0)+(1)]*A[3*(1)+(2)] - A[3*(0)+(2)]*A[3*(1)+(1)];
		float C21 = A[3*(0)+(2)]*A[3*(1)+(0)] - A[3*(0)+(0)]*A[3*(1)+(2)];
		float C22 = A[3*(0)+(0)]*A[3*(1)+(1)] - A[3*(0)+(1)]*A[3*(1)+(0)];
		float det = A[3*(0)+(0)]*C00 + A[3*(0)+(1)]*C01 + A[3*(0)+(2)]*C02;

		if (fabsf(det) < 1e-12f) return false;
		{
				float id = 1.0f / det;
				invA[3*(0)+(0)] = C00*id; invA[3*(0)+(1)] = C10*id; invA[3*(0)+(2)] = C20*id;
				invA[3*(1)+(0)] = C01*id; invA[3*(1)+(1)] = C11*id; invA[3*(1)+(2)] = C21*id;
				invA[3*(2)+(0)] = C02*id; invA[3*(2)+(1)] = C12*id; invA[3*(2)+(2)] = C22*id;
		}
		return true;
}

void NormalizeQuat(float q[4])
{
    float n = sqrtf(q[0]*q[0] + q[1]*q[1]
                  + q[2]*q[2] + q[3]*q[3]);
    for (int i = 0; i < 4; i++) q[i] /= n;
}
void QuatConj(const float *q, float *out)
{
		out[0] =  q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = -q[3];
}
void QuatMul(const float *a, const float *b,float *out)
{
		float t[4];
    t[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    t[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    t[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    t[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
    for (int i = 0; i < 4; i++) out[i] = t[i];
}
void RelativeQuat(const float *quat1, const float *quat2, float *out)
{
	float q1_conj[4];
	QuatConj(quat1, q1_conj);
	QuatMul(q1_conj, quat2, out);
	return NormalizeQuat(out);
}
void QuatToMatrix(const float q[4], float R[3][3])
{
		float w=q[0], x=q[1], y=q[2], z=q[3];

    R[0][0] = 1-2*(y*y+z*z);
    R[0][1] = 2*(x*y-w*z);
    R[0][2] = 2*(x*z+w*y);

    R[1][0] = 2*(x*y+w*z);
    R[1][1] = 1-2*(x*x+z*z);
    R[1][2] = 2*(y*z-w*x);

    R[2][0] = 2*(x*z-w*y);
    R[2][1] = 2*(y*z+w*x);
    R[2][2] = 1-2*(x*x+y*y);	
}

void quatSetToIdentity(float *out)
{
		out[0] = 1.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
}
void quatApplyDelta(const float q[4], float delta, float *out)
{
		float half = 0.5f * delta;
		float yawCorrection[4] = {cosf(half), 0.0f, 0.0f, sinf(half)};
		QuatMul(yawCorrection, q, out);
}
void quatRotate(const float q[4], const float v[3], float *out)
{
		float w=q[0], x=q[1], y=q[2], z=q[3];
    float t[3];
    t[0] = (1.0f - 2.0f*y*y - 2.0f*z*z)*v[0] +
           2.0f*(y*x - w*z)*v[1] + 2.0f*(w*y + z*x)*v[2];
    t[1] = 2.0f*(w*z + y*x)*v[0] +
           (1.0f - 2.0f*x*x - 2.0f*z*z)*v[1] +
           2.0f*(y*z - x*w)*v[2];
    t[2] = 2.0f*(z*x - w*y)*v[0] + 2.0f*(w*x + z*y)*v[1] +
           (1.0f - 2.0f*x*x - 2.0f*y*y)*v[2];
    out[0] = t[0]; out[1] = t[1]; out[2] = t[2];
}