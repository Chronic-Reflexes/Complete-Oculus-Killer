// Head position filter: a small Kalman filter for the motion sensor.
//
// State (world frame, y up): position p, velocity v, and the accelerometer bias b (IMU frame).
// It is driven by every IMU sample (gravity-free world acceleration of that point, ~1 kHz) and
// corrected by camera-tracking (Basalt) positions, which arrive ~50-70 ms after the moment they describe.
// The driver keeps a short history of filter states so a late camera position is applied at
// the moment it belongs to and the samples after it are replayed (see driver_main.cpp).
//
// This replaces "dead-reckon from the last camera pose, then glide the jump in over 0.1 s":
// that bridge trusted Basalt's velocity for the newest frame, which is poor during hard
// movement, and the glide carried the error on after the head stopped ("momentum").
#pragma once
#include <cmath>
#include <cstring>

struct HeadKF {
	double x[9] = {};  // p(3) v(3) b(3)
	double P[81] = {}; // covariance, row-major 9x9
	bool ok = false;

	// noise (tunable): accel white noise incl. orientation/model error (m/s^2/sqrt(Hz)),
	// accel bias random walk (m/s^2/sqrt(s))
	double sig_a = 0.1, sig_b = 0.02;

	void Init(const double p[3], const double v[3], double sig_p, double sig_v)
	{
		std::memset(x, 0, sizeof(x));
		std::memset(P, 0, sizeof(P));
		for (int i = 0; i < 3; i++) {
			x[i] = p[i];
			x[3 + i] = v[i];
			P[i * 9 + i] = sig_p * sig_p;
			P[(3 + i) * 9 + 3 + i] = sig_v * sig_v;
			P[(6 + i) * 9 + 6 + i] = 0.05 * 0.05;
		}
		ok = true;
	}

	// R: world-from-IMU rotation (row-major 3x3), aw: gravity-free world acceleration measured
	// at this sample (bias included), dt: seconds since the previous sample
	void Propagate(const double R[9], const double aw[3], double dt)
	{
		if (!ok || dt <= 0) return;
		// acceleration with the bias removed: a = aw - R b
		double rb[3];
		for (int i = 0; i < 3; i++) rb[i] = R[i * 3] * x[6] + R[i * 3 + 1] * x[7] + R[i * 3 + 2] * x[8];
		for (int i = 0; i < 3; i++) {
			const double a = aw[i] - rb[i];
			x[i] += x[3 + i] * dt + 0.5 * a * dt * dt;
			x[3 + i] += a * dt;
		}
		// F = [[I, I dt, -R dt^2/2], [0, I, -R dt], [0, 0, I]]
		double F[81] = {};
		for (int i = 0; i < 9; i++) F[i * 9 + i] = 1;
		for (int i = 0; i < 3; i++) {
			F[i * 9 + 3 + i] = dt;
			for (int j = 0; j < 3; j++) {
				F[i * 9 + 6 + j] = -0.5 * R[i * 3 + j] * dt * dt;
				F[(3 + i) * 9 + 6 + j] = -R[i * 3 + j] * dt;
			}
		}
		double FP[81], N[81];
		Mul(F, P, FP);
		MulT(FP, F, N); // F P F^T
		// process noise: white acceleration (integrated into v and p) and bias random walk
		const double qa = sig_a * sig_a, qb = sig_b * sig_b;
		for (int i = 0; i < 3; i++) {
			N[i * 9 + i] += qa * dt * dt * dt / 3;
			N[i * 9 + 3 + i] += qa * dt * dt / 2;
			N[(3 + i) * 9 + i] += qa * dt * dt / 2;
			N[(3 + i) * 9 + 3 + i] += qa * dt;
			N[(6 + i) * 9 + 6 + i] += qb * dt;
		}
		std::memcpy(P, N, sizeof(P));
	}

	// Position measurement z (m). sig_across is the standard deviation perpendicular to axis,
	// sig_along the standard deviation along it (the cameras' look: range is the noisy part).
	// Returns the innovation length.
	double UpdatePos(const double z[3], double sig_across, const double axis[3], double sig_along)
	{
		double y[3] = {z[0] - x[0], z[1] - x[1], z[2] - x[2]};
		const double s2 = sig_across * sig_across;
		const double extra = sig_along * sig_along - s2;
		// S = P[0:3,0:3] + sig_across^2 I + (sig_along^2 - sig_across^2) axis axis^T
		double S[9];
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				S[i * 3 + j] = P[i * 9 + j] + (i == j ? s2 : 0) + extra * axis[i] * axis[j];
		double Si[9];
		if (!Inv3(S, Si)) return std::sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
		// K = P[:,0:3] Si   (9x3)
		double K[27];
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 3; j++) {
				double s = 0;
				for (int k = 0; k < 3; k++) s += P[i * 9 + k] * Si[k * 3 + j];
				K[i * 3 + j] = s;
			}
		for (int i = 0; i < 9; i++) x[i] += K[i * 3] * y[0] + K[i * 3 + 1] * y[1] + K[i * 3 + 2] * y[2];
		// P = (I - K H) P, H = [I 0 0]  ->  P -= K * P[0:3,:]
		double N[81];
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 9; j++)
				N[i * 9 + j] = P[i * 9 + j] - (K[i * 3] * P[j] + K[i * 3 + 1] * P[9 + j] + K[i * 3 + 2] * P[18 + j]);
		// keep it symmetric
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 9; j++) P[i * 9 + j] = 0.5 * (N[i * 9 + j] + N[j * 9 + i]);
		return std::sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
	}

	// Velocity measurement z (m/s), standard deviation sig (m/s). A zero measurement while the
	// headset is still takes leftover speed out and lets the accelerometer bias be learned,
	// including on the axis the cameras are not using for position.
	void UpdateVel(const double z[3], double sig)
	{
		if (!ok) return;
		double y[3] = {z[0] - x[3], z[1] - x[4], z[2] - x[5]};
		double S[9];
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				S[i * 3 + j] = P[(3 + i) * 9 + (3 + j)] + (i == j ? sig * sig : 0);
		double Si[9];
		if (!Inv3(S, Si)) return;
		double K[27];
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 3; j++) {
				double s = 0;
				for (int k = 0; k < 3; k++) s += P[i * 9 + 3 + k] * Si[k * 3 + j];
				K[i * 3 + j] = s;
			}
		for (int i = 0; i < 9; i++) x[i] += K[i * 3] * y[0] + K[i * 3 + 1] * y[1] + K[i * 3 + 2] * y[2];
		// H picks velocity: P -= K * P[3:6, :]
		double N[81];
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 9; j++)
				N[i * 9 + j] = P[i * 9 + j] - (K[i * 3] * P[3 * 9 + j] + K[i * 3 + 1] * P[4 * 9 + j] + K[i * 3 + 2] * P[5 * 9 + j]);
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 9; j++) P[i * 9 + j] = 0.5 * (N[i * 9 + j] + N[j * 9 + i]);
	}

	static void Mul(const double *A, const double *B, double *C) // C = A B (9x9)
	{
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 9; j++) {
				double s = 0;
				for (int k = 0; k < 9; k++) s += A[i * 9 + k] * B[k * 9 + j];
				C[i * 9 + j] = s;
			}
	}
	static void MulT(const double *A, const double *B, double *C) // C = A B^T (9x9)
	{
		for (int i = 0; i < 9; i++)
			for (int j = 0; j < 9; j++) {
				double s = 0;
				for (int k = 0; k < 9; k++) s += A[i * 9 + k] * B[j * 9 + k];
				C[i * 9 + j] = s;
			}
	}
	static bool Inv3(const double *m, double *o)
	{
		const double d = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
		                 m[2] * (m[3] * m[7] - m[4] * m[6]);
		if (std::fabs(d) < 1e-30) return false;
		const double id = 1.0 / d;
		o[0] = (m[4] * m[8] - m[5] * m[7]) * id;
		o[1] = (m[2] * m[7] - m[1] * m[8]) * id;
		o[2] = (m[1] * m[5] - m[2] * m[4]) * id;
		o[3] = (m[5] * m[6] - m[3] * m[8]) * id;
		o[4] = (m[0] * m[8] - m[2] * m[6]) * id;
		o[5] = (m[2] * m[3] - m[0] * m[5]) * id;
		o[6] = (m[3] * m[7] - m[4] * m[6]) * id;
		o[7] = (m[1] * m[6] - m[0] * m[7]) * id;
		o[8] = (m[0] * m[4] - m[1] * m[3]) * id;
		return true;
	}
};
