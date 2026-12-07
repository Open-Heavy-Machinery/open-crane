/* SPDX-License-Identifier: Apache-2.0 */
/* Build against an open-crank build (see README). stdin: luff_deg boom_m bar per line; stdout: the oracle's utilisation, as accept_crane.c computes it */
#include <stdio.h>
#include "opencrank/runtime/bench.h"
#include "opencrank/crane.h"
int main(void) {
    const CraneParams *p = oc_bench_machine("crane")->crane;
    double l, b, bar;
    while (scanf("%lf %lf %lf", &l, &b, &bar) == 3) {
        double rad = l * 3.14159265358979323846 / 180.0;
        double load = crane_load_from_cylinder_t(p, rad, b, bar), chart = crane_chart_t(p, b, crane_radius_m(p, rad, b));
        printf("%.4f\n", chart > 0 ? 100.0 * load / chart : 1000.0);
    }
    return 0;
}
