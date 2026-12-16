/* vidamp.c - the uA733 / NE592 video amplifier model: see vidamp.h. */
#include "vidamp.h"

#include <math.h>

#include "links/chip_pins.h"

/* K, 2re and R_int as vidamp.h derives them */
const vidamp_model_t VIDAMP_UA733 = { "uA733", 40000.0 / 3.0, 100.0 / 3.0, 1280.0, 4.7 };
const vidamp_model_t VIDAMP_NE592 = { "NE592", 1.4e4, 32.0, 0.0, 4.0 };

enum { P_INA = 1, P_G2A = 3, P_EA = 4, P_VN = 5, P_OUTA = 7, P_OUTB = 8, P_VP = 10, P_EB = 11, P_G2B = 12, P_INB = 14 };

static double last(const pin_run_t *r) { return r && r->n ? r->v[r->n - 1] : NAN; }

static void put(port_t *p, int k, double v, ps_t now) {
    float f = (float)v;
    pin_drive_samples(p, k, &f, 1, 1e9, now);
    p->run[k].sum = 0;
}

void vidamp_settle(port_t *p, const vidamp_model_t *m, ps_t now) {
    chip_release(p);
    double vp = last(port_in_run(p, P_VP)), vn = last(port_in_run(p, P_VN));
    if (isnan(vn) && DRV_STRENGTH(p->in[P_VN]) >= S_STRONG && !DRV_LEVEL(p->in[P_VN])) vn = 0.0;
    if (isnan(vp) || isnan(vn) || vp - vn < VIDAMP_V_MIN) {
        for (int k = 1; k <= p->npins; k++) pin_drive_no_samples(p, k);
        return;
    }
    double a = last(port_in_run(p, P_INA)), b = last(port_in_run(p, P_INB));
    if (isnan(a)) a = vn;
    if (isnan(b)) b = vn;

    /* the emitters, and the current the board's network between them draws */
    put(p, P_EA, a - VIDAMP_VBE, now);
    put(p, P_EB, b - VIDAMP_VBE, now);
    const pin_run_t *ia = port_in_run(p, P_EA), *ib = port_in_run(p, P_EB);
    double i_ext = 0;
    int n = 0;
    if (ia && ia->sum) { i_ext += last(ia); n++; }
    if (ib && ib->sum) { i_ext -= last(ib); n++; }
    if (n) i_ext /= n;
    double i_int = m->r_int > 0 ? (a - b) / (m->r_int + m->re2) : 0.0;

    double vd = m->k_ohm * (i_ext + i_int);
    double lim = m->swing / 2;
    if (vd > lim) vd = lim;
    if (vd < -lim) vd = -lim;
    double cm = vp - VIDAMP_CM_DROP;
    put(p, P_OUTA, cm + vd / 2, now);
    put(p, P_OUTB, cm - vd / 2, now);
    pin_drive_no_samples(p, P_G2A);
    pin_drive_no_samples(p, P_G2B);
}
