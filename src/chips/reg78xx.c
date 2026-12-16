/* reg78xx.c - the 78xx positive regulator as an analog part: see reg78xx.h. */
#include "reg78xx.h"

#include <math.h>

/*                       part      vo   min   max  vi_test vd   iq     iscp isc35 svr */
const reg78xx_spec_t REG_L7805C = { "L7805C", 5.0, 4.75, 5.25, 10.0, 2.0, 0.008, 2.2, 0.75, 62 };
const reg78xx_spec_t REG_L7812C = { "L7812C", 12.0, 11.4, 12.6, 19.0, 2.0, 0.008, 2.2, 0.35, 55 };

void reg78xx_init(reg78xx_t *r, const reg78xx_spec_t *spec) {
    r->spec = spec;
    r->vout = r->iout = r->iin = 0;
    r->fault = REG_OK;
}

double reg78xx_eval(reg78xx_t *r, double vin, double iout) {
    const reg78xx_spec_t *s = r->spec;
    r->iout = iout > 0 ? iout : 0;
    if (r->fault != REG_OK) {
        r->iin = 0;
        r->vout = -1;
        return -1;
    }
    r->iin = vin > 0 ? r->iout + s->iq : 0;
    double v = s->vo + (vin - s->vi_test) * pow(10.0, -s->svr_db / 20.0);
    double drop = vin - s->vd;
    if (drop < v) v = drop;
    if (v < 0) v = 0;
    if (r->iout > s->iscp && r->vout > 0) {
        double held = r->vout * s->iscp / r->iout;     /* the load's resistance at the limit */
        if (held < v) v = held;
    }
    r->vout = v;
    return v;
}
