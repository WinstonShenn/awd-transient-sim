/* Inputs of the simulation.
 *
 * Python writes one text file with a line per input: "name count value value ...".
 * Every name below must be in the file and every name in the file must be below, so a
 * misspelled or missing parameter stops the run instead of being silently ignored.
 * All values are SI: m, kg, s, N, rad, W, V, A. Arrays marked [2] are {front, rear}. */
#ifndef PARAMS_H
#define PARAMS_H
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* X(name) */
#define SCALARS(X)                                                                        \
  /* car */                                                                               \
  X(mass) X(sprung_mass) X(sprung_cg_height) X(sprung_cg_x) X(Ixx) X(Iyy) X(Izz)         \
  X(wheel_radius) X(wheel_inertia) X(upright_spin_inertia) X(gravity) X(air_density)       \
  /* aero */                                                                              \
  X(ClA) X(CdA) X(x_cp) X(aero_map_on)                               \
  /* tire in the vertical direction, grip scale, lag */                                   \
  X(tire_stiffness) X(tire_damping) X(rim_gap) X(rim_stiffness) X(grip_scale)              \
  X(rolling_resistance) X(relax_scale) X(relax_long) X(carcass_damping)                                       \
  /* steering */                                                                          \
  X(rack_per_steer) X(rack_travel) X(rack_speed)                                           \
  /* brakes and drivetrain */                                                             \
  X(brake_bias_front) X(gear_ratio) X(gear_efficiency) X(inverter_efficiency)              \
  X(use_efficiency_map) X(constant_efficiency) X(power_limit) X(torque_lag)                \
  X(grip_share) X(slip_start) X(slip_band) X(yaw_gain) X(yaw_moment_max)                   \
  /* battery */                                                                           \
  X(use_pack) X(cells_series) X(cells_parallel) X(cell_capacity_ah) X(cell_current_max)    \
  X(cell_voltage_min) X(pack_extra_resistance) X(initial_soc)                              \
  /* driver */                                                                            \
  X(look_base) X(look_time) X(path_gain) X(curv_preview_m) X(curv_preview_s)               \
  X(yaw_rate_gain) X(speed_gain) X(slide_start) X(slide_band)                              \
  /* scenario */                                                                          \
  X(mode) X(t_end) X(dt) X(v_start) X(v_stop) X(radius) X(pedal) X(drop_height)            \
  X(pitch_start) X(roll_start) X(snap_time) X(road_scale) X(steer_sweep)                   \
  X(steer_sweep_start) X(steer_sweep_time)                                                 \
  X(obstacle_height) X(obstacle_length) X(obstacle_at) X(obstacle_side)

/* X(name, largest size) */
#define ARRAYS(X)                                                                         \
  X(unsprung_mass, 2) X(x_axle, 2) X(half_track, 2) X(spring_rate, 2) X(damper_free_length, 2)                 \
  X(bump_touch_length, 2) X(rubber_stiffness, 2) X(rubber_damping, 2) X(rubber_travel, 2)  \
  X(stop_stiffness, 2) X(stop_damping, 2) X(bump_low, 2) X(bump_high, 2)                   \
  X(rebound_low, 2) X(rebound_high, 2) X(damper_knee, 2) X(damper_friction, 2)             \
  X(arb_rate, 2) X(static_camber, 2) X(static_toe, 2)                                                       \
  X(aero_pitch, 32) X(aero_pitch_cl, 32) X(aero_pitch_cd, 32) X(aero_pitch_cop, 32)        \
  X(aero_roll, 32) X(aero_roll_cl, 32) X(aero_roll_cd, 32)                                 \
  X(tire_fy, 14) X(tire_mz, 11) X(tire_fx, 7) X(tire_fx_load, 16) X(tire_fx_ratio, 16)     \
  X(tire_mu, 2) X(relax_load, 32) X(relax_length, 32)                                      \
  X(motor_rpm, 64) X(motor_torque, 64)                                                     \
  X(eff_rpm, 64) X(eff_torque, 64) X(eff_map, 4096)                                        \
  X(cell_soc, 64) X(cell_ocv, 64) X(cell_resistance, 64)

typedef struct {
#define X(n) double n;
  SCALARS(X)
#undef X
#define X(n, max) double n[max]; int n_##n;
  ARRAYS(X)
#undef X
} Params;
static Params P;

typedef struct { const char *name; double *value; int max; int *count; int seen; } Field;
static Field fields[] = {
#define X(n) {#n, &P.n, 1, NULL, 0},
  SCALARS(X)
#undef X
#define X(n, max) {#n, P.n, max, &P.n_##n, 0},
  ARRAYS(X)
#undef X
};
enum { N_FIELDS = sizeof fields / sizeof *fields };

static void fail(const char *what, const char *name) { fprintf(stderr, "%s: %s\n", what, name); exit(1); }

static void read_params(const char *path) {
  FILE *f = fopen(path, "r");
  if (!f) fail("cannot open", path);
  char name[64]; int count;
  while (fscanf(f, "%63s %d", name, &count) == 2) {
    Field *q = NULL;
    for (int i = 0; i < N_FIELDS; i++) if (!strcmp(fields[i].name, name)) q = &fields[i];
    if (!q) fail("unknown parameter", name);
    if (count > q->max || count < 1) fail("wrong number of values", name);
    for (int i = 0; i < count; i++) if (fscanf(f, "%lf", &q->value[i]) != 1) fail("bad value", name);
    if (q->count) *q->count = count; else if (count != 1) fail("expected one value", name);
    q->seen = 1;
  }
  fclose(f);
  for (int i = 0; i < N_FIELDS; i++) if (!fields[i].seen) fail("missing parameter", fields[i].name);
}

/* ---- small helpers used everywhere ---- */
static double clamp(double a, double lo, double hi) { return a < lo ? lo : a > hi ? hi : a; }

/* straight-line interpolation in a table, held flat past both ends */
static double interp(const double *x, const double *y, int n, double at) {
  if (at <= x[0]) return y[0];
  for (int i = 0; i < n - 1; i++)
    if (at < x[i + 1]) return y[i] + (y[i + 1] - y[i]) * (at - x[i]) / (x[i + 1] - x[i]);
  return y[n - 1];
}
#define TABLE(x, y, at) interp(P.x, P.y, P.n_##x, at)
#endif
