/* Suspension: kinematics table lookup, spring, damper, bump rubber and stops. */
#ifndef SUSPENSION_H
#define SUSPENSION_H
#include "params.h"

/* columns of the kinematics table, written by transim/kinematics.py. "slope" is per meter of wheel travel */
enum { DAMPER_LEN, DAMPER_SLOPE, ARB_ANGLE, ARB_SLOPE, DX_CP, DY_CP, DZ_CP, TOE, CAMBER, DX_WC, KIN_COLS };
typedef struct { int nz, nr; double z0, dz, r0, dr, *v; } KinTable;
static KinTable kin[2];   /* front, rear */

static void read_exact(FILE *f, double *to, size_t n) { if (fread(to, 8, n, f) != n) fail("short read", "binary input"); }
static void read_kinematics(const char *path) {
  FILE *f = fopen(path, "rb"); if (!f) fail("cannot open", path);
  for (int a = 0; a < 2; a++) {
    double h[6]; read_exact(f, h, 6); KinTable *k = &kin[a];
    k->nz = (int)h[0]; k->nr = (int)h[1]; k->z0 = h[2]; k->dz = h[3]; k->r0 = h[4]; k->dr = h[5];
    size_t n = (size_t)k->nz * k->nr * KIN_COLS; k->v = malloc(8 * n); read_exact(f, k->v, n);
  }
  fclose(f);
}

/* read between the four nearest table entries */
static void kin_lookup(const KinTable *k, double z, double rack, double *o) {
  double u = clamp((z - k->z0) / k->dz, 0, k->nz - 1.000001); int i = (int)u; double f = u - i;
  double w = k->nr > 1 ? clamp((rack - k->r0) / k->dr, 0, k->nr - 1.000001) : 0; int j = (int)w; double g = w - j;
  int right = k->nr > 1 ? KIN_COLS : 0;
  const double *a = k->v + (i * k->nr + j) * KIN_COLS, *b = a + k->nr * KIN_COLS;
  for (int c = 0; c < KIN_COLS; c++)
    o[c] = (1 - f) * ((1 - g) * a[c] + g * a[c + right]) + f * ((1 - g) * b[c] + g * b[c + right]);
  /* past the ends of the table the damper and bar keep moving at the last slope */
  double top = k->z0 + (k->nz - 1) * k->dz, past = z < k->z0 ? z - k->z0 : z > top ? z - top : 0;
  o[DAMPER_LEN] += o[DAMPER_SLOPE] * past; o[ARB_ANGLE] += o[ARB_SLOPE] * past;
}

/* damper force, v > 0 is compression. Soft slope up to the knee speed, second slope after it, plus friction */
static double damper_force(int axle, double v) {
  double a = fabs(v), knee = P.damper_knee[axle];
  double low = v > 0 ? P.bump_low[axle] : P.rebound_low[axle], high = v > 0 ? P.bump_high[axle] : P.rebound_high[axle];
  double f = a < knee ? low * a : low * knee + high * (a - knee);
  f += P.damper_friction[axle] * tanh(a / 0.003);
  return v > 0 ? f : -f;
}

/* spring plus stops into Fs, damper plus stop damping into Fd. L is the damper length, v its compression speed */
static void spring_damper(int axle, double L, double v, double *Fs, double *Fd) {
  *Fs = P.spring_rate[axle] * (P.damper_free_length[axle] - L);
  *Fd = damper_force(axle, v);
  double squash = P.bump_touch_length[axle] - L;
  if (squash > 0) {                                   /* bump rubber from first touch */
    *Fs += P.rubber_stiffness[axle] * squash; *Fd += P.rubber_damping[axle] * v;
    double solid = squash - P.rubber_travel[axle];
    if (solid > 0) { *Fs += P.stop_stiffness[axle] * solid; *Fd += P.stop_damping[axle] * v; }   /* then metal */
  }
  double over = L - P.damper_free_length[axle];
  if (over > 0) { *Fs = -P.stop_stiffness[axle] * over; *Fd += P.stop_damping[axle] * v * 0.5; }  /* full droop */
}
#endif
