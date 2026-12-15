/* spindle_servo_test.c - the Atari 1050 spindle speed servo, closed: U5 (the LM2917 block) on the
 * 1050's servo parts (spindle_rig.c), the TM50 spindle block on J1, a clamped diskette on the hub.
 *
 * What it checks, and against what:
 *   - VR2 can be set for 288 RPM (FSM: 208.3 ms +-1 ms per turn), and the running voltages then
 *     agree with the ones Sams CD13 prints for a working drive (loosely: those are single-digit
 *     meter readings);
 *   - spin-up from rest is within the TM50 manual's "motor start time one second maximum", and
 *     J1-1 sits near the 10 V Sams gives for a motor starting;
 *   - a diskette clamped at speed costs a short dip and no lasting error;
 *   - faults give the wrong RPM: VR2 at its ends, the tachometer open or shorted, a slipping belt
 *     (the tach is on the motor, so the motor keeps its speed and the disk does not), Q6 open or
 *     shorted, R62 to ground as the official sheet reads it (no base drive: the motor never
 *     turns), R81 130K as the official sheet reads it.
 * Sams' "adjust VR2 for 300 RPM" is checked against the FSM's 288 RPM window. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "spindle_rig.h"
#include "blocks/tm50_spindle/tm50_spindle.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static rig_cfg_t base(double vr2) {
    rig_cfg_t c = { .vr2 = vr2, .r81 = 150e3, .clamped = true };
    return c;
}

/* The steady hub speed with the motor on from rest, after `settle` s, over `over` s. */
static double steady(const rig_cfg_t *cfg, const char *key, const char *value, double settle, double over) {
    rig_t *r = rig_new(cfg);
    if (key) block_set(rig_spindle(r), key, value);
    rig_motor(r, true);
    rig_run(r, settle);
    double rpm = rig_measure_rpm(r, over);
    rig_free(r);
    return rpm;
}

/* VR2's position for a hub speed, as a technician turns it: secant steps on the measured speed. */
static double set_vr2(double rpm, double r81) {
    rig_cfg_t c = base(0.5);
    c.r81 = r81;
    double x0 = 0.45, x1 = 0.65;
    c.vr2 = x0; double y0 = steady(&c, NULL, NULL, 0.8, 0.4) - rpm;
    c.vr2 = x1; double y1 = steady(&c, NULL, NULL, 0.8, 0.4) - rpm;
    for (int i = 0; i < 6 && fabs(y1) > 0.2; i++) {
        double x2 = x1 - y1 * (x1 - x0) / (y1 - y0);
        x0 = x1; y0 = y1; x1 = fmin(fmax(x2, 0.0), 1.0);
        c.vr2 = x1; y1 = steady(&c, NULL, NULL, 0.8, 0.4) - rpm;
    }
    return x1;
}

int main(void) {
    /* 1. Speed calibration (FSM 2-4: "Adjust VR2 for a speed of 208.3 milliseconds +/- 1.0") */
    double pos = set_vr2(288.0, 150e3);
    rig_cfg_t cfg = base(pos);
    rig_t *r = rig_new(&cfg);
    rig_motor(r, true);
    rig_run(r, 1.0);
    double rpm = rig_measure_rpm(r, 1.0), period = 60000.0 / rpm;
    printf("VR2 at %.3f of its travel: hub %.2f RPM, %.2f ms a turn\n", pos, rpm, period);
    CHECK(fabs(period - 208.3) <= 1.0, "speed calibration: %.2f ms a turn", period);
    double v9 = rig_v(r, "U5_9"), v10 = rig_v(r, "U5_10"), v3 = rig_v(r, "U5_3"), i = 0, me = 0, q4b = 0, v5 = 0, drv = 0;
    const int n = 200;
    for (int k = 0; k < n; k++) {              /* means over 10 tach cycles, as a meter shows them */
        rig_run(r, 0.15e-3);
        i += rig_motor_current(r); me += rig_v(r, "MOTOR+"); q4b += rig_v(r, "Q4B");
        v5 += rig_v(r, "U5_5"); drv += rig_v(r, "DRIVE");
    }
    i /= n; me /= n; q4b /= n; v5 /= n; drv /= n;
    printf("running (sim / Sams CD13): U5-9 %.2f / 7.7 V, U5-10 %.2f / 4.0, U5-3,4 %.2f / 4.0, U5-5 %.2f / 1.7, "
           "Q6 B %.2f / 7.9, Q6 E (J1-1) %.2f / 7.0, Q4 B %.2f / 0.2; motor %.2f A\n", v9, v10, v3, v5, drv, me, q4b, i);
    CHECK(v9 > 7.4 && v9 < 7.8, "U5 V+ %.2f V", v9);
    CHECK(fabs(v3 - v10) < 0.06, "op amp inputs %.3f / %.3f V", v3, v10);
    CHECK(v10 > 3.4 && v10 < 4.4, "VR2 wiper %.2f V (Sams 4.0)", v10);
    CHECK(v5 > 1.2 && v5 < 2.2, "U5-5 %.2f V (Sams 1.7)", v5);
    CHECK(me > 6.0 && me < 8.0, "J1-1 %.2f V (Sams 7.0)", me);
    CHECK(q4b > 0.1 && q4b < 0.3, "Q4 base %.2f V (Sams 0.2)", q4b);
    CHECK(drv > 7.0 && drv < 9.0, "Q6 base %.2f V (Sams 7.9)", drv);
    CHECK(fabs(rig_hub_rpm(r) - 288.0) < 3.0, "the HUB port carries %.1f RPM", rig_hub_rpm(r));

    /* 3. Load: the diskette unclamped at speed, then clamped again */
    rig_clamp(r, false);
    rig_run(r, 1.0);
    double free_rpm = rig_measure_rpm(r, 0.5);
    rig_clamp(r, true);
    double dip = 1e9;
    for (int k = 0; k < 200; k++) { rig_run(r, 1e-3); double h = rig_hub_rpm(r); if (h < dip) dip = h; }
    rig_run(r, 0.6);
    double back = rig_measure_rpm(r, 0.5);
    printf("load: no diskette %.2f RPM; clamped at speed: dips to %.1f, back to %.2f\n", free_rpm, dip, back);
    CHECK(fabs(free_rpm - rpm) < 1.5, "speed without a diskette %.2f vs %.2f", free_rpm, rpm);
    CHECK(dip < back - 1.0 && dip > 0.8 * back, "a clamp shows as a dip (%.1f)", dip);
    CHECK(fabs(back - rpm) < 1.0, "the servo takes the load back to %.2f (%.2f)", rpm, back);

    /* motor off: N MOTOR CONTROL high, Q4 takes Q6's base: the drive coasts to a stop */
    rig_motor(r, false);
    double t0 = rig_time(r), stop = -1;
    for (int k = 0; k < 2000 && stop < 0; k++) { rig_run(r, 1e-3); if (rig_hub_rpm(r) < 1.0) stop = rig_time(r) - t0; }
    double voff = rig_v(r, "MOTOR+");
    printf("motor off: J1-1 %.2f V, hub stops in %.3f s\n", voff, stop);
    CHECK(stop > 0 && stop < 1.0, "coasts to a stop (%.3f s)", stop);
    CHECK(voff < 0.5, "J1-1 with the motor off %.2f V", voff);
    rig_free(r);

    /* 2. Spin-up from rest */
    r = rig_new(&cfg);
    rig_run(r, 0.02);
    rig_motor(r, true);
    t0 = rig_time(r);
    double vstart = 0, within = -1;
    for (int k = 0; k < 1500; k++) {
        rig_run(r, 1e-3);
        if (k == 10) vstart = rig_v(r, "MOTOR+");
        double h = rig_hub_rpm(r);
        if (fabs(h - 288.0) > 0.01 * 288.0) within = -1;
        else if (within < 0) within = rig_time(r) - t0;
    }
    printf("spin-up: J1-1 %.2f V at 10 ms (Sams: 10 V while starting); within 1%% of 288 RPM to stay after %.3f s\n",
           vstart, within);
    CHECK(vstart > 9.0 && vstart < 11.0, "J1-1 while starting %.2f V", vstart);
    CHECK(within > 0 && within < 1.0, "spin-up within the TM50's one second (%.3f s)", within);
    rig_free(r);

    /* 4. Faults: each gives the wrong speed */
    rig_cfg_t c = base(0.0);
    double lo = steady(&c, NULL, NULL, 1.5, 0.5);
    c.vr2 = 1.0;
    double hi = steady(&c, NULL, NULL, 1.5, 0.5);
    printf("VR2 at its ends: %.1f and %.1f RPM\n", lo, hi);
    CHECK(lo < 100, "VR2 at the CR22 end: %.1f RPM", lo);
    CHECK(hi > 400, "VR2 at the R66 end: %.1f RPM", hi);

    double open = steady(&cfg, "tach", "open", 1.5, 0.5);
    double shorted = steady(&cfg, "tach", "short", 1.5, 0.5);
    printf("tach open: %.1f RPM; tach shorted: %.1f RPM (the servo drives flat out)\n", open, shorted);
    CHECK(open > 400 && shorted > 400, "a dead tach runs away (%.1f, %.1f)", open, shorted);

    r = rig_new(&cfg);
    block_set(rig_spindle(r), "belt_slip", "0.85");
    rig_motor(r, true);
    rig_run(r, 1.5);
    double slow = rig_measure_rpm(r, 0.5), mot = rig_motor_rpm(r);
    rig_free(r);
    r = rig_new(&cfg);
    block_set(rig_spindle(r), "belt_slip", "0.97");
    rig_motor(r, true);
    rig_run(r, 1.5);
    double gone = rig_measure_rpm(r, 0.5), mot2 = rig_motor_rpm(r);
    rig_free(r);
    printf("belt slip 0.85: hub %.1f RPM, motor %.0f RPM; slip 0.97: hub %.1f RPM, motor %.0f RPM (motor at 4 x 288 = 1152)\n",
           slow, mot, gone, mot2);
    CHECK(slow < 0.97 * 288 && slow > 50, "a slipping belt turns the disk slowly (%.1f)", slow);
    CHECK(gone < 30, "a belt with no grip leaves the disk standing (%.1f)", gone);
    CHECK(fabs(mot - 1152) < 30 && fabs(mot2 - 1152) < 30, "the motor keeps its speed (%.0f, %.0f)", mot, mot2);

    c = cfg; c.q6_open = true;
    double q6o = steady(&c, NULL, NULL, 1.0, 0.5);
    c = cfg; c.q6_short = true;
    double q6s = steady(&c, NULL, NULL, 1.5, 0.5);
    printf("Q6 open: %.1f RPM; Q6 C-E short: %.1f RPM\n", q6o, q6s);
    CHECK(q6o < 1, "Q6 open: %.1f RPM", q6o);
    CHECK(q6s > 400, "Q6 shorted: %.1f RPM", q6s);

    c = cfg; c.r62_to_gnd = true;
    r = rig_new(&c);
    rig_motor(r, true);
    rig_run(r, 1.0);
    double g = rig_measure_rpm(r, 0.5), vg = rig_v(r, "MOTOR+");
    rig_free(r);
    printf("R62 to ground (official reading): %.1f RPM, J1-1 %.2f V: no base drive, the motor never turns\n", g, vg);
    CHECK(g < 1 && vg < 0.5, "R62 to ground: %.1f RPM, %.2f V", g, vg);

    c = cfg; c.r81 = 130e3;
    double r130 = steady(&c, NULL, NULL, 1.0, 0.5);
    printf("R81 130K (official reading) at the same VR2: %.1f RPM (150/130 x 288 = 332)\n", r130);
    CHECK(fabs(r130 - 332.3) < 5, "R81 130K: %.1f RPM", r130);

    /* Sams: "Adjust Speed Control (VR2) for 300 RPMs" against the FSM's 208.3 ms +-1 ms */
    double p300 = set_vr2(300.0, 150e3);
    c = base(p300);
    double s300 = steady(&c, NULL, NULL, 1.0, 1.0);
    printf("set for Sams' 300 RPM: VR2 %.3f, %.2f ms a turn: the FSM speed test (208.3 +-1 ms) fails\n", p300, 60000.0 / s300);
    CHECK(fabs(60000.0 / s300 - 208.3) > 1.0, "300 RPM passes the FSM window");

    printf("%s\n", fails ? "spindle_servo: FAILED" : "spindle_servo: all passed");
    return fails != 0;
}
