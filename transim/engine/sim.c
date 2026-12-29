/* Transient simulation of a four motor Formula SAE car, 14 degrees of freedom.
 *
 *   body:    x, y, yaw, heave, roll, pitch                 (6)
 *   wheels:  4 vertical positions, 4 spins                 (8)
 *   plus two slip lag states per tire, the rack position, and the battery's state of charge.
 *
 * Axes: x forward, y left, z up. Roll > 0 lifts the left side, pitch > 0 drops the nose.
 * Wheel order: 0 front left, 1 front right, 2 rear left, 3 rear right. Axle 0 front, 1 rear.
 *
 * usage: sim params.txt kinematics.bin track.bin road.bin out.bin
 * The Python side writes the inputs, see transim/engine.py. Every step does the same things in the
 * same order: driver, steering, suspension positions, aero, torque split, four corners, body, save, integrate.
 */
#include "params.h"
#include "tire.h"
#include "suspension.h"
#include "powertrain.h"

enum { FOLLOW_TRACK = 0, DROP = 1, SPIN = 2, CIRCLE = 3, STRAIGHT = 4 };   /* values of "mode" */
enum { RUNNING = 0, FINISHED = 1, LEFT_TRACK = 2 };

static int is_right(int i) { return i % 2; }
static double side(int i) { return is_right(i) ? 1 : -1; }   /* tables are for the right wheel, the left mirrors */

/* ---- everything that is integrated ---- */
typedef struct {
  double t, s;                                   /* time, distance along the track */
  double x, y, yaw, vx, vy, yaw_rate;            /* on the ground, speeds in the car's axes */
  double z, roll, pitch, dz, droll, dpitch;      /* body on its springs, 0 = design position */
  double zw[4], dzw[4], spin[4];                 /* wheel heights and spin speeds */
  double slip_ratio[4], slip_angle[4];           /* lagged slips */
  double motor[4], brake[4];                     /* torques at the wheels */
  double rack;
} State;

/* results of one step that the next step, or the output file, needs */
typedef struct {
  double ax, ay, yaw_accel, path_error, v_target, yaw_rate_target, dc_power;
  double Fx[4], Fy[4], Fz[4], Mz[4], obstacle[4];           /* tire forces in the car's axes */
  double travel[4], damper_length[4], spring[4], damper[4];
  double ax_wheel[4], ay_wheel[4], az_wheel[4], spin_accel[4], bar_torque[2];
} Loads;

static State S;
static Loads Q;
static double xw[4], yw[4];    /* wheel positions from the car's center of gravity */
static double xb[4];           /* the same from the body's own center of gravity, which sits a little elsewhere */

/* ================================ track, road, obstacle ================================ */
static struct { int n; double ds, *s, *k, *x, *y, *v, *a, *yaw; } track;
static struct { int n; double ds, *left, *right; } road;

static double *read_column(FILE *f, int n) { double *a = malloc(8 * (size_t)n); read_exact(f, a, n); return a; }
static void read_track(const char *path) {
  FILE *f = fopen(path, "rb"); if (!f) fail("cannot open", path);
  double h[2]; read_exact(f, h, 2); track.n = (int)h[0]; track.ds = h[1];
  double **c[] = {&track.s, &track.k, &track.x, &track.y, &track.v, &track.a, &track.yaw};
  for (int i = 0; i < 7; i++) *c[i] = read_column(f, track.n);
  fclose(f);
}
static void read_road(const char *path) {
  FILE *f = fopen(path, "rb"); if (!f) fail("cannot open", path);
  double h[2]; read_exact(f, h, 2); road.n = (int)h[0]; road.ds = h[1];
  road.left = read_column(f, road.n); road.right = read_column(f, road.n); fclose(f);
}
static double along_track(const double *column, double s) {
  double u = s / track.ds; int i = (int)u;
  if (i < 0) return column[0];
  if (i >= track.n - 1) return column[track.n - 1];
  return column[i] + (column[i + 1] - column[i]) * (u - i);
}
static double road_height(const double *column, double s) {
  if (P.road_scale == 0 || s < 0) return 0;
  double u = fmod(s, (road.n - 2) * road.ds) / road.ds; int i = (int)u;
  return P.road_scale * (column[i] + (column[i + 1] - column[i]) * (u - i));
}

/* square curb (height > 0) or pothole (height < 0), traced by a rigid circle of the tire's radius,
 * then averaged over 31 mm because the carcass rounds the corner over. Stored every millimeter. */
enum { N_OBSTACLE = 4000 };
static double obstacle[N_OBSTACLE];
static void build_obstacle(void) {
  static double raw[N_OBSTACLE]; double R = P.wheel_radius; int reach = (int)(R * 1000 - 3);
  for (int i = 0; i < N_OBSTACLE; i++) {
    double x = i * 0.001 - 0.5, top = -1;
    for (int j = -reach; j <= reach; j++) {
      double u = j * 0.001, at = x + u, ground = at > 0 && at < P.obstacle_length ? P.obstacle_height : 0;
      top = fmax(top, ground + sqrt(R * R - u * u) - R);
    }
    raw[i] = obstacle[i] = top;
  }
  for (int i = 15; i < N_OBSTACLE - 15; i++) {
    double sum = 0; for (int j = -15; j <= 15; j++) sum += raw[i + j];
    obstacle[i] = sum / 31;
  }
}
static double obstacle_height(int wheel, double *slope) {
  *slope = 0;
  int hits = P.obstacle_side == 0 || (P.obstacle_side == 1) == is_right(wheel);   /* 0 both, 1 right, 2 left */
  double u = (S.s + xw[wheel] - xw[0] - P.obstacle_at + 0.5) / 0.001;
  if (P.obstacle_height == 0 || !hits || u < 1 || u > N_OBSTACLE - 3) return 0;
  int i = (int)u;
  *slope = clamp((obstacle[i + 1] - obstacle[i]) / 0.001, -1.2, 1.2);
  return obstacle[i] + (obstacle[i + 1] - obstacle[i]) * (u - i);
}

/* ======================================= driver ======================================= */
typedef struct { double steer, force; } Driver;   /* front wheel angle, total tire force wanted (+ drive) */

static int follow_track(Driver *d, double dt) {
  /* where are we? nearest track point close to the last one */
  int start = (int)(S.s / track.ds) - 5, near; if (start < 0) start = 0;
  double best = 1e9; near = start;
  for (int i = start; i < start + 25 && i < track.n; i++) {
    double e = (S.x - track.x[i]) * (S.x - track.x[i]) + (S.y - track.y[i]) * (S.y - track.y[i]);
    if (e < best) { best = e; near = i; }
  }
  double c = cos(track.yaw[near]), s = sin(track.yaw[near]), dx = S.x - track.x[near], dy = S.y - track.y[near];
  S.s = near * track.ds + dx * c + dy * s;
  Q.path_error = -dx * s + dy * c;
  if (near >= track.n - 30) return FINISHED;
  if (fabs(Q.path_error) > 3 || S.vx < 0.5) return LEFT_TRACK;

  /* curvature: the track's, read a little ahead, minus a correction for the error at a look-ahead point */
  double slide = atan2(S.vy, fmax(S.vx, 0.5));
  double heading = remainder(S.yaw - along_track(track.yaw, S.s), 2 * M_PI) + slide;
  double ahead = P.look_base + P.look_time * S.vx;
  double k_track = along_track(track.k, S.s + P.curv_preview_m + P.curv_preview_s * S.vx);
  double error = Q.path_error + ahead * sin(heading);
  double k = clamp(k_track - 2 * error / (ahead * ahead) * P.path_gain, -0.34, 0.34);

  /* yaw rate target, capped at what the tires can hold, smoothed over 30 ms */
  static double target = 0;
  double W = P.mass * P.gravity, down = 0.5 * P.air_density * S.vx * S.vx * P.ClA;
  double ay_max = 1.02 * mu_side(W / 4) * (1 + down / W) * P.gravity, r_max = ay_max / fmax(S.vx, 3);
  double r = clamp(k * S.vx, -r_max, r_max);
  target += (r - target) * dt / 0.03; Q.yaw_rate_target = target;

  /* front side force that turns the car at that rate, then the slip angle that makes that force */
  static double N_front = 1300;
  double L = P.x_axle[0] - P.x_axle[1];
  N_front += (Q.Fz[0] + Q.Fz[1] + 10 - N_front) * dt / 0.05;
  double Fy = P.mass * -P.x_axle[1] / L * S.vx * r + P.Izz * P.yaw_rate_gain * (r - S.yaw_rate) / L;
  double most = mu_side(N_front / 2) * N_front, used = fmin(fabs(Fy) / most, 0.97);
  double slip = slip_for_force(used * most / 2, N_front / 2);
  d->steer = atan2(S.vy + P.x_axle[0] * S.yaw_rate, fmax(S.vx, 1)) + (Fy > 0 ? slip : -slip);

  /* pedals: planned acceleration plus a correction, eased off when the rear steps out */
  Q.v_target = along_track(track.v, S.s + 0.02 * S.vx);
  d->force = P.mass * (along_track(track.a, S.s + 0.03 * S.vx) + P.speed_gain * (Q.v_target - S.vx));
  double extra = fabs(slide + P.x_axle[1] * k_track) - P.slide_start;
  if (d->force > 0) d->force *= clamp(1 - fmax(0, extra) / P.slide_band, 0, 1);
  return RUNNING;
}

/* steer for a circle: geometry, a little for understeer, and a correction on yaw rate */
static double circle_steer(double curvature, double gain) {
  double L = P.x_axle[0] - P.x_axle[1];
  return atan(L * curvature) + 0.0030 * curvature * S.vx * S.vx + gain * (curvature * S.vx - S.yaw_rate);
}
static double hold_speed(double v) { return P.mass * 4 * (v - S.vx); }

static int driver(Driver *d, double dt) {
  double t = S.t; int mode = (int)P.mode; d->steer = d->force = 0;
  if (mode == FOLLOW_TRACK) return follow_track(d, dt);
  if (mode == CIRCLE) {                                    /* skidpad, with an optional change of direction */
    double k = 1 / P.radius * clamp(t / 2, 0, 1);
    if (P.steer_sweep != 0) k *= 1 - 2 * clamp((t - P.steer_sweep_start) / P.steer_sweep_time, 0, 1);
    d->steer = circle_steer(k, 0.25); Q.v_target = P.v_start; d->force = hold_speed(P.v_start);
  }
  if (mode == STRAIGHT) {                                  /* full pedal from 0.5 s, optional steering sweep */
    d->force = P.pedal == 0 ? hold_speed(P.v_start) : t < 0.5 ? 0 : P.pedal > 0 ? 1e5 : -1e5;
    if ((P.pedal < 0 && S.vx < 1) || S.vx > P.v_stop) return FINISHED;
    if (P.steer_sweep != 0 && t > P.steer_sweep_start)
      d->steer = P.steer_sweep * 0.52 * sin(2 * M_PI * (t - P.steer_sweep_start) / P.steer_sweep_time);
  }
  if (mode == SPIN) {                                      /* corner, then steer snap with locked brakes */
    d->steer = circle_steer(1 / P.radius * clamp(t / 1.2, 0, 1), 0.2); d->force = hold_speed(P.v_start);
    if (t > P.snap_time) { d->steer = 0.44 * clamp((t - P.snap_time) / 0.18, 0, 1); d->force = 0; }
    if (t > P.snap_time + 0.3 && hypot(S.vx, S.vy) < 0.8) return FINISHED;
  }
  return RUNNING;
}

/* the rack chases the steering demand with a limit on travel and speed */
static void move_rack(double steer, double dt) {
  double goal = clamp(clamp(steer, -0.52, 0.52) * P.rack_per_steer, -P.rack_travel, P.rack_travel);
  S.rack += clamp((goal - S.rack) / 0.03, -P.rack_speed, P.rack_speed) * dt;
}

/* ================================ torque split between wheels ================================ */
static double sum4(const double *a) { return a[0] + a[1] + a[2] + a[3]; }

/* motor and brake torque demand at each wheel for a total force F at the tires */
static void split_torque(double F, double *motor, double *brake) {
  double R = P.wheel_radius, grip[4];
  for (int i = 0; i < 4; i++) {                            /* what each tire has left after its side force */
    motor[i] = brake[i] = 0;
    double side_most = mu_side(Q.Fz[i]) * Q.Fz[i], used = fabs(Q.Fy[i]) / (side_most + 1);
    grip[i] = P.grip_share * fx_ratio(Q.Fz[i]) * side_most * sqrt(fmax(1 - used * used, 0.02));
  }
  if ((int)P.mode == SPIN && S.t > P.snap_time) return;
  if (F > 0) {
    double total = sum4(grip) + 1;
    for (int i = 0; i < 4; i++) {
      double T = clamp(F * grip[i] / total, 0, grip[i]) * R;
      T = fmin(T, wheel_torque_limit(S.spin[i]));
      motor[i] = T * clamp(1 - (S.slip_ratio[i] - P.slip_start) / P.slip_band, 0, 1);
    }
    limit_power(motor, S.spin);
  } else {
    for (int i = 0; i < 4; i++) {
      double share = (i < 2 ? P.brake_bias_front : 1 - P.brake_bias_front) / 2;
      double T = fmin(-F * share, grip[i]) * R;
      brake[i] = -T * clamp(1 - (-S.slip_ratio[i] - P.slip_start) / P.slip_band, 0, 1);
    }
  }
  if ((int)P.mode == FOLLOW_TRACK && P.yaw_gain > 0) {     /* torque vectoring on the yaw rate error */
    double Mw = clamp(P.yaw_gain * (Q.yaw_rate_target - S.yaw_rate), -P.yaw_moment_max, P.yaw_moment_max);
    double dF = Mw / (P.half_track[0] + P.half_track[1]);
    for (int i = 0; i < 4; i++) {
      int other = (i + 2) % 4;
      double T = side(i) * dF * grip[i] / (grip[i] + grip[other] + 1) * R;
      double most = fmin(wheel_torque_limit(S.spin[i]), grip[i] * R);
      motor[i] = clamp(motor[i] + T, -most, most);
    }
    limit_power(motor, S.spin);
  }
}

/* ======================================= aero ======================================= */
static void aero(double pitch_static, double *down, double *drag, double *x_cp) {
  double q = 0.5 * P.air_density * S.vx * fabs(S.vx), cl = 1, cd = 1; *x_cp = P.x_cp;
  if (P.aero_map_on) {                                     /* factors against nose up angle and roll, degrees */
    double nose_up = -(S.pitch - pitch_static) * 180 / M_PI, roll = fabs(S.roll) * 180 / M_PI;
    cl = TABLE(aero_pitch, aero_pitch_cl, nose_up) * TABLE(aero_roll, aero_roll_cl, roll);
    cd = TABLE(aero_pitch, aero_pitch_cd, nose_up) * TABLE(aero_roll, aero_roll_cd, roll);
    *x_cp += TABLE(aero_pitch, aero_pitch_cop, nose_up) * (P.x_axle[0] - P.x_axle[1]);
  }
  *down = fabs(q) * P.ClA * cl; *drag = q * P.CdA * cd;
  if (S.vx < 0) *down *= 0.3;                              /* wings do little going backwards */
}

/* ======================================= output ======================================= */
static const char *body_names = "t s x y yaw vx vy yaw_rate z roll pitch ax ay rack path_error bar_F bar_R "
                                "v_target yaw_accel dc_power pack_voltage pack_current soc energy_out energy_lost";
static const char *wheel_names = "Fx Fy Fz Mz travel damper_length spring damper ax_wheel ay_wheel az_wheel "
                                 "spin_accel spin slip_ratio slip_angle obstacle motor brake";
static void save(FILE *f) {
  float b[128]; int k = 0;
  double body[] = {S.t, S.s, S.x, S.y, S.yaw, S.vx, S.vy, S.yaw_rate, S.z, S.roll, S.pitch, Q.ax, Q.ay, S.rack,
                   Q.path_error, Q.bar_torque[0], Q.bar_torque[1], Q.v_target, Q.yaw_accel, Q.dc_power,
                   pack.voltage, pack.current, pack.soc, pack.energy_out, pack.energy_lost};
  const double *wheel[] = {Q.Fx, Q.Fy, Q.Fz, Q.Mz, Q.travel, Q.damper_length, Q.spring, Q.damper, Q.ax_wheel, Q.ay_wheel,
                           Q.az_wheel, Q.spin_accel, S.spin, S.slip_ratio, S.slip_angle, Q.obstacle, S.motor, S.brake};
  for (size_t i = 0; i < sizeof body / 8; i++) b[k++] = (float)body[i];
  for (size_t j = 0; j < sizeof wheel / sizeof *wheel; j++) for (int i = 0; i < 4; i++) b[k++] = (float)wheel[j][i];
  fwrite(b, 4, k, f);
}

/* wheel travel at which the damper is fully extended */
static double droop_travel(int axle) {
  double lo = -0.12, hi = 0.05, o[KIN_COLS];
  for (int i = 0; i < 40; i++) {
    double mid = (lo + hi) / 2; kin_lookup(&kin[axle], mid, 0, o);
    if (o[DAMPER_LEN] > P.damper_free_length[axle]) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}

/* ===================================== main loop ===================================== */
int main(int argc, char **argv) {
  if (argc != 6) { fprintf(stderr, "usage: sim params.txt kinematics.bin track.bin road.bin out.bin\n"); return 1; }
  read_params(argv[1]); read_kinematics(argv[2]); read_track(argv[3]); read_road(argv[4]); build_obstacle();
  FILE *out = fopen(argv[5], "wb"); if (!out) fail("cannot write", argv[5]);
  fprintf(out, "%s | %s\n", body_names, wheel_names);

  const double G = P.gravity, H = P.sprung_cg_height, R = P.wheel_radius, dt = P.dt;
  const int mode = (int)P.mode, every = (int)((P.obstacle_height != 0 ? 0.00025 : 0.001) / dt + 0.5);
  for (int i = 0; i < 4; i++) { xw[i] = P.x_axle[i / 2]; xb[i] = xw[i] - P.sprung_cg_x; yw[i] = -side(i) * P.half_track[i / 2]; S.spin[i] = P.v_start / R; }
  S.vx = P.v_start; S.roll = P.roll_start; S.pitch = P.pitch_start; pack.soc = P.initial_soc; pack.voltage = pack_ocv();
  if (mode == DROP) {                                      /* body and wheels in the air, dampers fully extended */
    S.z = P.drop_height - droop_travel(0);
    for (int i = 0; i < 4; i++) S.zw[i] = P.drop_height + yw[i] * S.roll - xb[i] * S.pitch;
  } else S.t = -1.5;                                       /* first 1.5 s: let the car settle on its springs */

  double pitch_static = 0, road_before[4] = {0}, worst_error = 0; int status = RUNNING;
  for (long n = 0; S.t < P.t_end; S.t += dt, n++) {
    const int settling = S.t < 0;
    const double speed = hypot(S.vx, S.vy);
    if (settling) pitch_static = S.pitch;

    /* 1. driver and steering */
    Driver d = {0, 0};
    if (!settling) {
      status = driver(&d, dt); worst_error = fmax(worst_error, fabs(Q.path_error));
      if (status != RUNNING) break;
      move_rack(d.steer, dt);
    }

    /* 2. suspension position at each corner, from the kinematics table */
    double k[4][KIN_COLS], dtravel[4], toe[4];
    for (int i = 0; i < 4; i++) {
      double body = S.z + yw[i] * S.roll - xb[i] * S.pitch, dbody = S.dz + yw[i] * S.droll - xb[i] * S.dpitch;
      Q.travel[i] = S.zw[i] - body; dtravel[i] = S.dzw[i] - dbody;
      kin_lookup(&kin[i / 2], Q.travel[i], side(i) * S.rack, k[i]);
      Q.damper_length[i] = k[i][DAMPER_LEN]; toe[i] = side(i) * (k[i][TOE] + P.static_toe[i / 2]);
    }
    for (int a = 0; a < 2; a++) Q.bar_torque[a] = P.arb_rate[a] * (k[2 * a + 1][ARB_ANGLE] - k[2 * a][ARB_ANGLE]);

    /* 3. aero, then motor and brake torques */
    double down, drag, x_cp, motor[4], brake[4];
    aero(pitch_static, &down, &drag, &x_cp);
    split_torque(d.force + drag, motor, brake);
    int locked[4] = {0};
    if (mode == SPIN && S.t > P.snap_time + 0.05) { locked[2] = locked[3] = 1; locked[0] = locked[1] = S.t > P.snap_time + 0.7; }

    /* 4. the four corners */
    double Fz_body = 0, Mx = 0, My = 0, Fx = 0, Fy = 0, Mz = 0;
    for (int i = 0; i < 4; i++) {
      const int a = i / 2; const double right = side(i), mu_mass = P.unsprung_mass[a];
      S.motor[i] += (motor[i] - S.motor[i]) * dt / P.torque_lag;
      S.brake[i] += (brake[i] - S.brake[i]) * dt / P.torque_lag;

      /* ground height under the wheel and how fast it rises */
      double at = mode == FOLLOW_TRACK ? S.s + xw[i] - xw[0] : speed * fmax(S.t, 0) + xw[i], slope = 0;
      double ground = mode == DROP ? 0 : road_height(is_right(i) ? road.right : road.left, at + 5);
      double dground = n > 0 && !settling ? (ground - road_before[i]) / dt : 0;
      if (fabs(dground) > 3) dground = 0;
      road_before[i] = ground;
      if (!settling) { ground += obstacle_height(i, &slope); dground += slope * S.vx; }

      /* tire load: a spring and damper, and the rim once the tire is squashed flat */
      double squash = ground - S.zw[i], N = P.tire_stiffness * squash;
      if (squash > P.rim_gap) N += P.rim_stiffness * (squash - P.rim_gap);
      N = N <= 0 ? 0 : fmax(N + P.tire_damping * (dground - S.dzw[i]), 0);

      /* speed of the contact patch, along and across the wheel. Track change and roll move it sideways */
      double ux = S.vx - S.yaw_rate * yw[i];
      double uy = S.vy + S.yaw_rate * xw[i] + (settling ? 0 : right * k[i][DY_CP] * dtravel[i] + S.droll * H);
      double c = cos(toe[i]), s = sin(toe[i]), along = ux * c + uy * s, across = -ux * s + uy * c;
      if (locked[i]) S.spin[i] = 0;

      /* slips lag behind: they build over a rolled distance, not at once */
      double relax_side = P.relax_scale * TABLE(relax_load, relax_length, N);
      double slip_rate = (S.spin[i] * R - along - fabs(along) * S.slip_ratio[i]) / P.relax_long;
      S.slip_ratio[i] += dt * slip_rate;
      S.slip_angle[i] += dt * (-across - fabs(along) * S.slip_angle[i]) / relax_side;
      S.slip_ratio[i] = clamp(S.slip_ratio[i], -3, 3); S.slip_angle[i] = clamp(S.slip_angle[i], -3, 3);
      if (settling) S.slip_ratio[i] = S.slip_angle[i] = 0;

      double fx = 0, fy = 0; Q.Mz[i] = 0;
      if (N > 1 && !settling) {
        double lean = -right * (k[i][CAMBER] + P.static_camber[a]) - S.roll;
        double stretch = clamp(P.carcass_damping * slip_rate, -0.05, 0.05);   /* rubber resists being wound up */
        tire_forces(S.slip_ratio[i] + stretch, S.slip_angle[i], lean, N, &fx, &fy, &Q.Mz[i]);
        if (speed < 0.5) { fx *= speed / 0.5; fy *= speed / 0.5; }
      }
      double rolling = P.rolling_resistance * N * R * tanh(S.spin[i]);
      Q.spin_accel[i] = locked[i] ? 0 : (S.motor[i] + S.brake[i] - fx * R - rolling) / P.wheel_inertia;

      /* forces in the car's axes. An obstacle's face pushes back through the wheel center */
      Q.Fz[i] = N; Q.obstacle[i] = -N * slope;
      Q.Fx[i] = fx * c - fy * s + Q.obstacle[i]; Q.Fy[i] = fx * s + fy * c;

      spring_damper(a, Q.damper_length[i], -k[i][DAMPER_SLOPE] * dtravel[i], &Q.spring[i], &Q.damper[i]);

      /* vertical force from the wheel into the body, by virtual work: each force times how far it moves per
       * meter of wheel travel. The DY and DX terms are the jacking and anti effects of the links. The motor sits on
       * the upright, so spinning up the wheel twists the upright back: the same as a force at the ground and the
       * opposite one at the hub */
      double r2 = S.yaw_rate * S.yaw_rate;
      Q.ax_wheel[i] = Q.ax - r2 * xw[i] - Q.yaw_accel * yw[i];
      Q.ay_wheel[i] = Q.ay - r2 * yw[i] + Q.yaw_accel * xw[i];
      double fx_net = Q.Fx[i] - mu_mass * Q.ax_wheel[i], fy_net = Q.Fy[i] - mu_mass * Q.ay_wheel[i];
      if (settling) fx_net = fy_net = 0;
      double up = (Q.spring[i] + Q.damper[i]) * -k[i][DAMPER_SLOPE] + right * Q.bar_torque[a] * k[i][ARB_SLOPE]
                - fy_net * right * k[i][DY_CP] - (fx_net - Q.obstacle[i]) * k[i][DX_CP] - Q.obstacle[i] * k[i][DX_WC];
      up -= P.upright_spin_inertia * Q.spin_accel[i] / R * (k[i][DX_CP] - k[i][DX_WC]);
      Q.az_wheel[i] = (N - mu_mass * G - up) / mu_mass;

      Fz_body += up;
      Mx += yw[i] * up + H * Q.Fy[i] - (H - R) * mu_mass * Q.ay_wheel[i];
      My += -xb[i] * up - H * Q.Fx[i] + (H - R) * mu_mass * Q.ax_wheel[i];
      Fx += Q.Fx[i]; Fy += Q.Fy[i]; Mz += xw[i] * Q.Fy[i] - yw[i] * Q.Fx[i] + Q.Mz[i];
    }

    /* 5. body: Newton for each axis */
    double az = (Fz_body - down) / P.sprung_mass - G, roll_accel = Mx / P.Ixx, pitch_accel = (My + (x_cp - P.sprung_cg_x) * down) / P.Iyy;
    Q.ax = (Fx - drag) / P.mass; Q.ay = Fy / P.mass; Q.yaw_accel = Mz / P.Izz;
    if (settling) { Q.ax = Q.ay = Q.yaw_accel = 0; S.dz *= 1 - 4 * dt; S.droll *= 1 - 4 * dt; S.dpitch *= 1 - 4 * dt; }

    /* 6. battery */
    if (!settling) {
      Q.dc_power = 0; for (int i = 0; i < 4; i++) Q.dc_power += motor_dc_power(S.motor[i], S.spin[i]);
      pack_step(Q.dc_power, dt);
    }
    if (n % every == 0 && !settling) save(out);

    /* 7. integrate: speeds first, then positions with the new speeds (semi-implicit Euler) */
    S.dz += az * dt; S.droll += roll_accel * dt; S.dpitch += pitch_accel * dt;
    S.z += S.dz * dt; S.roll += S.droll * dt; S.pitch += S.dpitch * dt;
    for (int i = 0; i < 4; i++) {
      S.dzw[i] += Q.az_wheel[i] * dt; S.zw[i] += S.dzw[i] * dt;
      S.spin[i] = settling ? S.vx / R : S.spin[i] + Q.spin_accel[i] * dt;
    }
    if (!settling) {
      double vx = S.vx + (Q.ax + S.yaw_rate * S.vy) * dt, vy = S.vy + (Q.ay - S.yaw_rate * S.vx) * dt;
      S.vx = vx; S.vy = vy; S.yaw_rate += Q.yaw_accel * dt; S.yaw += S.yaw_rate * dt;
      S.x += (vx * cos(S.yaw) - vy * sin(S.yaw)) * dt; S.y += (vx * sin(S.yaw) + vy * cos(S.yaw)) * dt;
      if (mode != FOLLOW_TRACK) S.s += speed * dt;
    }
    if (!isfinite(S.z + S.vx + S.vy)) { fprintf(stderr, "the simulation blew up at t = %.3f s\n", S.t); return 2; }
  }
  fclose(out);
  printf("%.9g %.9g %d %.9g\n", S.t, S.s, status == LEFT_TRACK, worst_error);
  return 0;
}
