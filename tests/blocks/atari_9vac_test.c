/* atari_9vac_test.c - the Atari 9 V AC adapter at its plug: what it puts on the link, its
 * parameters and faults, the plug fitting only its own family, unplugging, save and load. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "blocks/atari_9vac/atari_9vac.h"
#include "graph/state.h"
#include "links/ac_power_9v.h"
#include "links/chip_pins.h"

static int fails;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fails++; } } while (0)

static const block_class_t JACK = { .type = "jack", .title = "a 9 V AC jack" };

/* The highest and lowest sample of what the jack reads over one second of the adapter's steps. */
static void sweep(graph_t *g, block_t *x, port_t *jack, double *hi, double *lo, int *covered) {
    *hi = -1e9; *lo = 1e9; *covered = 0;
    for (int i = 0; i < 2500; i++) {                 /* 2500 steps of 400 us */
        ps_t t = x->now;
        graph_run(g, t + 1);
        const pin_run_t *r = port_in_run(jack, AC9V_PIN);
        double v;
        for (int j = 0; j < AC9V_SPAN; j++) {
            if (!ac9v_sample(r, t + (ps_t)j * 25000000u, &v)) continue;
            (*covered)++;
            if (v > *hi) *hi = v;
            if (v < *lo) *lo = v;
        }
    }
}

struct kv { char k[16][16]; char v[16][16]; int n; };
static void put(void *ctx, const char *k, const char *v) {
    struct kv *p = ctx;
    snprintf(p->k[p->n], 16, "%s", k);
    snprintf(p->v[p->n], 16, "%s", v);
    p->n++;
}
static const char *get(const struct kv *p, const char *k) {
    for (int i = 0; i < p->n; i++) if (!strcmp(p->k[i], k)) return p->v[i];
    return "";
}

int main(void) {
    graph_t g;
    graph_init(&g);
    block_t *x = atari_9vac_create();
    CHECK(x != NULL, "made");
    block_t load = { .cls = &JACK, .name = "load" };
    port_t jack;
    port_init_wires(&jack, &load, "J13", AC9V_FAMILY, AC9V_PINS);
    load.ports = &jack; load.nports = 1;
    graph_add(&g, x); graph_add(&g, &load);

    port_t *plug = block_port(x, "PLUG");
    CHECK(plug && !strcmp(plug->family, "atari-9vac") && plug->npins == 2, "one plug, family atari-9vac, 2 contacts");
    const ac9v_source_t *src = plug->parts;
    CHECK(src && fabs(src->r_ohm - 3.0 / (31.0 / 9.0)) < 1e-9, "winding resistance from the rating: (12 - 9) / (31 / 9) ohm");

    /* only its own family */
    block_t other = { .cls = &JACK, .name = "kim" };
    port_t leads;
    port_init_wires(&leads, &other, "LEADS", "supply-5-12", 3);
    CHECK(link_refusal(plug, &leads) != NULL, "a 9 V AC plug does not go into a +5/+12 V terminal");
    port_t dc;
    port_init_wires(&dc, &other, "PWR", "dc-power-xl", 4);
    CHECK(link_refusal(plug, &dc) != NULL, "nor into an 800XL's 5 V DC socket");

    /* nothing at the jack until plugged */
    CHECK(port_in_run(&jack, AC9V_PIN) == NULL && ac9v_source(&jack) == NULL, "unplugged: no waveform, no source");
    CHECK(graph_link(&g, plug, &jack) != NULL, "plugged in");
    graph_carry(&g);
    CHECK(DRV_STRENGTH(jack.in[AC9V_PIN]) == S_SUPPLY && DRV_STRENGTH(jack.in[AC9V_SLEEVE]) == S_SUPPLY,
          "live: both contacts are held by a supply");
    CHECK(ac9v_source(&jack) == src, "the jack sees the winding's resistance");

    double hi, lo;
    int covered;
    sweep(&g, x, &jack, &hi, &lo, &covered);
    CHECK(covered == 2500 * AC9V_SPAN, "every sample of every step is in the run the jack reads");
    CHECK(fabs(hi - 12.0 * sqrt(2.0)) < 0.01 && fabs(lo + 12.0 * sqrt(2.0)) < 0.01, "open-circuit peak 12 V * sqrt 2 both ways");
    printf("open circuit: %+.3f .. %+.3f V\n", lo, hi);

    /* the mains frequency, from the time between the first and last rising zero crossing */
    {
        static const char *const hz[] = { "60", "50" };
        for (int k = 0; k < 2; k++) {
            block_set(x, "hz", hz[k]);
            int cross = 0; double prev = 0, first = 0, last = 0; bool have = false;
            for (int i = 0; i < 2500; i++) {
                ps_t t = x->now;
                graph_run(&g, t + 1);
                const pin_run_t *r = port_in_run(&jack, AC9V_PIN);
                for (int j = 0; j < AC9V_SPAN; j++) {
                    double v;
                    ps_t ts = t + (ps_t)j * 25000000u;
                    if (!ac9v_sample(r, ts, &v)) continue;
                    if (have && prev < 0 && v >= 0) {
                        double tc = (double)ts * 1e-12 - 25e-6 * v / (v - prev);
                        if (!cross++) first = tc;
                        last = tc;
                    }
                    prev = v; have = true;
                }
            }
            double f = (cross - 1) / (last - first);
            printf("hz=%s: %.4f Hz measured\n", hz[k], f);
            CHECK(fabs(f - (k ? 50 : 60)) < 0.01, "the mains frequency set");
        }
        block_set(x, "hz", "60");
    }

    /* the wall plug */
    CHECK(block_set(x, "mains", "off") == NULL, "mains off");
    graph_carry(&g);
    CHECK(port_in_run(&jack, AC9V_PIN) == NULL && jack.in[AC9V_PIN] == DRV_Z && jack.in[AC9V_SLEEVE] == DRV_Z,
          "no mains: nothing at the jack");
    x->cls->power(x, true);
    graph_carry(&g);
    CHECK(port_in_run(&jack, AC9V_PIN) != NULL && DRV_LEVEL(jack.in[AC9V_PIN]), "the power hook is the wall plug");

    /* faults */
    CHECK(block_set(x, "fault", "open-winding") == NULL, "open winding");
    graph_carry(&g);
    CHECK(port_in_run(&jack, AC9V_PIN) == NULL && jack.in[AC9V_PIN] == DRV_Z, "open winding: nothing at the jack");
    CHECK(block_set(x, "fault", "low-output") == NULL && block_set(x, "low_ratio", "0.5") == NULL, "low output");
    sweep(&g, x, &jack, &hi, &lo, &covered);
    CHECK(fabs(hi - 6.0 * sqrt(2.0)) < 0.01, "low output at 0.5: 6 V rms open circuit");
    CHECK(block_set(x, "fault", "none") == NULL, "fault cleared");
    CHECK(block_set(x, "fault", "melted") != NULL, "an unknown fault is refused");
    CHECK(block_set(x, "vac", "13") != NULL, "a rated voltage above the open-circuit one is refused");
    CHECK(block_set(x, "low_ratio", "2") != NULL, "low_ratio past 1 is refused");
    CHECK(block_set(x, "volume", "11") != NULL, "an unknown parameter is refused");

    /* other ratings move the load line */
    CHECK(block_set(x, "v_open", "10.7") == NULL && block_set(x, "va", "20") == NULL, "another adapter's ratings");
    CHECK(fabs(src->r_ohm - 1.7 / (20.0 / 9.0)) < 1e-9, "r = (10.7 - 9) / (20 / 9)");

    /* params round trip and save/load */
    struct kv kv = { .n = 0 };
    x->cls->params(x, put, &kv);
    CHECK(!strcmp(get(&kv, "mains"), "on") && !strcmp(get(&kv, "hz"), "60") && !strcmp(get(&kv, "v_open"), "10.7") &&
          !strcmp(get(&kv, "va"), "20") && !strcmp(get(&kv, "vac"), "9") && !strcmp(get(&kv, "fault"), "none"),
          "params as set");
    block_t *y = atari_9vac_create();
    for (int i = 0; i < kv.n; i++) CHECK(block_set(y, kv.k[i], kv.v[i]) == NULL, "params rebuild the block");
    CHECK(fabs(((const ac9v_source_t *)y->ports[0].parts)->r_ohm - src->r_ohm) < 1e-12, "rebuilt: the same winding");
    block_set(x, "fault", "open-winding");
    state_out_t o = { 0 };
    x->cls->save(x, &o);
    block_t *z = atari_9vac_create();
    state_in_t in = { .buf = o.buf, .len = o.len };
    CHECK(z->cls->load(z, &in) == NULL && state_ok(&in), "loads its saved state");
    CHECK(z->ports[0].out[AC9V_PIN] == DRV_Z && fabs(((const ac9v_source_t *)z->ports[0].parts)->r_ohm - src->r_ohm) < 1e-12,
          "loaded: open winding, same ratings");
    state_out_free(&o);

    /* unplugging cuts it */
    block_set(x, "fault", "none");
    graph_unlink(&g, &jack);
    graph_carry(&g);
    CHECK(port_in_run(&jack, AC9V_PIN) == NULL && ac9v_source(&jack) == NULL, "unplugged: nothing at the jack");

    char why[200];
    CHECK(graph_audit(&g, why, sizeof why) == 0, "graph audit clean");

    x->cls->destroy(x); y->cls->destroy(y); z->cls->destroy(z);
    port_free(&jack); port_free(&leads); port_free(&dc);
    printf("%s\n", fails ? "atari_9vac: FAILED" : "atari_9vac: all passed");
    return fails != 0;
}
