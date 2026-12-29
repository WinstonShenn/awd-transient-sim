/* Powertrain: motor torque limit, motor efficiency map, inverter, and the battery pack. */
#ifndef POWERTRAIN_H
#define POWERTRAIN_H
#include "params.h"

static double motor_rpm(double wheel_speed) { return fabs(wheel_speed) * P.gear_ratio * 60 / (2 * M_PI); }

/* most torque one motor can put on its wheel at this speed */
static double wheel_torque_limit(double wheel_speed) {
  double rpm = motor_rpm(wheel_speed);
  if (rpm >= P.motor_rpm[P.n_motor_rpm - 1]) return 0;
  return TABLE(motor_rpm, motor_torque, rpm) * P.gear_ratio * P.gear_efficiency;
}

static int cell(const double *x, int n, double at, double *f) {   /* table cell and how far into it, 0 to 1 */
  int i = 0; while (i < n - 2 && at >= x[i + 1]) i++;
  *f = clamp((at - x[i]) / (x[i + 1] - x[i]), 0, 1); return i;
}
/* motor efficiency from the map: rows are speed, columns are torque. Held at the edge outside the map */
static double motor_efficiency(double rpm, double torque) {
  double f, g; int nt = P.n_eff_torque;
  int i = cell(P.eff_rpm, P.n_eff_rpm, rpm, &f), j = cell(P.eff_torque, nt, fabs(torque), &g);
  const double *a = P.eff_map + i * nt + j, *b = a + nt;
  return (1 - f) * ((1 - g) * a[0] + g * a[1]) + f * ((1 - g) * b[0] + g * b[1]);
}

/* power one motor takes from the pack for this torque at the wheel. Negative torque gives power back */
static double motor_dc_power(double wheel_torque, double wheel_speed) {
  if (!P.use_efficiency_map) return wheel_torque * fabs(wheel_speed) / P.constant_efficiency;
  double shaft_torque = wheel_torque / (P.gear_ratio * (wheel_torque > 0 ? P.gear_efficiency : 1 / P.gear_efficiency));
  double shaft_power = shaft_torque * fabs(wheel_speed) * P.gear_ratio;
  double eta = motor_efficiency(motor_rpm(wheel_speed), shaft_torque) * P.inverter_efficiency;
  return shaft_power > 0 ? shaft_power / eta : shaft_power * eta;
}

/* ---- battery: open circuit voltage behind a resistance, both read from the state of charge ---- */
typedef struct { double soc, voltage, current, energy_out, energy_lost; } Pack;
static Pack pack;

static double pack_ocv(void) { return P.cells_series * TABLE(cell_soc, cell_ocv, pack.soc); }
static double pack_resistance(void) {
  return P.cells_series / P.cells_parallel * TABLE(cell_soc, cell_resistance, pack.soc) + P.pack_extra_resistance;
}
/* most power the car may draw now: rules limit, cell current limit, lowest cell voltage */
static double power_available(void) {
  if (!P.use_pack) return P.power_limit;
  double U = pack_ocv(), R = pack_resistance();
  double I = fmin(P.cell_current_max * P.cells_parallel, (U - P.cell_voltage_min * P.cells_series) / R);
  I = clamp(I, 0, U / (2 * R));
  return fmin(P.power_limit, I * (U - I * R));
}
static void pack_step(double power, double dt) {
  pack.energy_out += power * dt;
  if (!P.use_pack) return;
  double U = pack_ocv(), R = pack_resistance();
  pack.voltage = (U + sqrt(fmax(U * U - 4 * R * power, 0))) / 2;   /* solves power = V (U - V) / R */
  pack.current = power / pack.voltage;
  pack.energy_lost += pack.current * pack.current * R * dt;
  pack.soc -= pack.current * dt / (P.cell_capacity_ah * 3600 * P.cells_parallel);
}

/* scale the driving torques down until the pack can supply them. Efficiency changes with torque, so repeat */
static void limit_power(double *torque, const double *wheel_speed) {
  double available = power_available();
  for (int pass = 0; pass < 5; pass++) {
    double drive = 0, returned = 0;
    for (int i = 0; i < 4; i++) { double p = motor_dc_power(torque[i], wheel_speed[i]); if (p > 0) drive += p; else returned += p; }
    if (drive + returned <= available * 1.0001) return;
    double scale = (available - returned) / drive;
    for (int i = 0; i < 4; i++) if (torque[i] > 0) torque[i] *= scale;
  }
}
#endif
