/* Tire: Magic Formula side force and aligning moment, nondimensional drive and brake force,
 * and combined slip. The coefficients come from the tire file, see docs and tools/update_tire.py.
 *
 * Signs inside this file: slip angle a >= 0, lean g > 0 means the top leans toward the side force. */
#ifndef TIRE_H
#define TIRE_H
#include "params.h"

enum { PCY1, PDY1, PDY2, PDY3, PEY1, PEY2, PEY4, PKY1, PKY2, PKY3, PHY3, PVY3, PVY4, FY_N0 };   /* tire_fy */
enum { QBZ1, QBZ2, QCZ1, QDZ1, QDZ2, QDZ3, QEZ1, QHZ3, QDR2, QDR3, QBR };                       /* tire_mz */
enum { FX_KX0, FX_KX1, FX_C, FX_E, FX_DE, FX_DCX, FX_DCY };                                     /* tire_fx */

/* peak side friction against load, best lean. A straight line, used by the driver and torque sharing */
static double mu_side(double N) { N = clamp(N, 0, 4000); return P.grip_scale * (P.tire_mu[0] + P.tire_mu[1] * N); }

/* peak drive force over peak side force at the same load */
static double fx_ratio(double N) { return TABLE(tire_fx_load, tire_fx_ratio, N); }

/* pure side force. The grip scale multiplies the peak only, not the stiffness at zero slip */
static double side_force(double a, double g, double N, double *peak, double *stiffness) {
  const double *p = P.tire_fy, N0 = p[FY_N0], df = (N - N0) / N0, S = P.grip_scale;
  double mu = fmax((p[PDY1] + p[PDY2] * df) * (1 - p[PDY3] * g * g), 0.5);
  double K = p[PKY1] * N0 * sin(2 * atan(N / (p[PKY2] * N0))) * (1 - p[PKY3] * g * g);
  double D = S * mu * N;
  double x = a + p[PHY3] * g;
  double B = K / (p[PCY1] * D);
  double E = fmin((p[PEY1] + p[PEY2] * df) * (1 - p[PEY4] * g * (x < 0 ? -1 : 1)), 1);
  double Bx = B * x;
  if (peak) { *peak = D; *stiffness = K; }
  return D * sin(p[PCY1] * atan(Bx - E * (Bx - atan(Bx)))) + S * N * (p[PVY3] + p[PVY4] * df) * g;
}

/* drive and brake force over its peak, against slip scaled by stiffness over peak */
static double long_shape(double u) {
  const double *p = P.tire_fx;
  double E = fmin(p[FX_E] + p[FX_DE] * (u < 0 ? -1 : 1), 1), b = u / p[FX_C];
  return sin(p[FX_C] * atan(b - E * (b - atan(b))));
}

/* both slips at once. k slip ratio, al slip angle, lean toward +y */
static void tire_forces(double k, double al, double lean, double N, double *Fx, double *Fy, double *Mz) {
  if (N < 5) { *Fx = *Fy = *Mz = 0; return; }
  const double *q = P.tire_mz, *x = P.tire_fx, N0 = P.tire_fy[FY_N0], S = P.grip_scale;
  double side = al < 0 ? -1 : 1, a = fabs(al), g = clamp(side * lean, -0.12, 0.12), Dy, Ky;
  side_force(a, g, N, &Dy, &Ky);
  double Dx = fx_ratio(N) * Dy, Kx = (x[FX_KX0] + x[FX_KX1] * fmin((N - N0) / N0, 1)) * N;

  /* scale both slips, add them like the sides of a right triangle, look both curves up there */
  double kb = Kx * k / Dx, ab = Ky * a / Dy, rho = hypot(kb, ab) + 1e-9;
  double cx = fabs(kb) / rho, cy = ab / rho, a_eq = rho * Dy / Ky;
  double px = fabs(long_shape(kb < 0 ? -rho : rho)), py = side_force(a_eq, g, N, 0, 0) / Dy;
  double mix = cx * cx * px + (1 - cx * cx) * py;
  *Fx = Dx * mix * kb / rho * (1 - x[FX_DCX] * cy * cx);
  double F = Dy * mix * cy * (1 - x[FX_DCY] * cx);
  *Fy = side * F;

  /* aligning moment: side force times trail, plus a part from lean */
  double Nmax = P.tire_fx_load[P.n_tire_fx_load - 1], df = (fmin(N, Nmax) - N0) / N0, R = P.wheel_radius;
  double s = a_eq / S + q[QHZ3] * g, Bs = q[QBZ1] * (1 + q[QBZ2] * df) * s;
  double trail = N / N0 * R * (q[QDZ1] + q[QDZ2] * df) * (1 + q[QDZ3] * g * g)
               * cos(q[QCZ1] * atan(Bs - q[QEZ1] * (Bs - atan(Bs))));
  double residual = S * N * R * (q[QDR2] + q[QDR3] * df) * g * cos(atan(q[QBR] * s));
  *Mz = side * (-trail * F + residual);
}

/* the driver asks the curve backwards: what slip angle gives this force? */
static double slip_for_force(double F, double N) {
  double lo = 0, hi = 0.14;
  for (int i = 0; i < 18; i++) {
    double mid = (lo + hi) / 2;
    if (side_force(mid, 0.02, N, 0, 0) < F) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}
#endif
