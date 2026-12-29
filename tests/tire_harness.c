/* prints engine/tire.h for a few slips, so that tests can compare it with transim/tire.py */
#include "../transim/engine/tire.h"
int main(int argc, char **argv) {
  if (argc != 2) return 1;
  read_params(argv[1]);
  double fx, fy, mz;
  for (int i = -4; i <= 4; i++) for (int j = -4; j <= 4; j++) for (int n = 1; n <= 5; n++) {
    tire_forces(i * 0.03, j * 0.04, 0.02, n * 350.0, &fx, &fy, &mz);
    printf("%.9g %.9g %.9g %.9g %.9g %.9g\n", i * 0.03, j * 0.04, n * 350.0, fx, fy, mz);
  }
  return 0;
}
