/* ca3086_analog.c - the CA3086 array in a board's circuit: see ca3086_analog.h. */
#include "ca3086_analog.h"

const an_bjt_model_t CA3086_NPN = { 9.7e-16, 100.0, 1.0, 100.0, 0.6e-12, 0.58e-12 };

/* collector, base, emitter of Q1..Q5 */
static const int cbe[5][3] = { { 1, 2, 3 }, { 5, 4, 3 }, { 8, 6, 7 }, { 11, 9, 10 }, { 14, 12, 13 } };

int ca3086_stamp(an_ckt_t *c, const int node[15], const char *const ref[5]) {
    int first = -1;
    for (int i = 0; i < 5; i++) {
        int e = an_add(c, AN_NPN, ref[i], node[cbe[i][0]], node[cbe[i][1]], node[cbe[i][2]], 0);
        if (e < 0) return -1;
        c->e[e].bjt = CA3086_NPN;
        if (first < 0) first = e;
    }
    return first;
}
