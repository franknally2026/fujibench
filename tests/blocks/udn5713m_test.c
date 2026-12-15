/* udn5713m_test.c - the UDN-5713M block at its pins, against the Sprague data sheet (IND502,
 * pp. 3-91..3-94): OR logic per driver with the common STROBE (output sinks only with both low),
 * unpowered and open inputs, the suppression diode common on pin 5, and the 1050's use of it
 * (U2: STROBE from U11 pin 10, inputs NS01/NS02, outputs to J15, pin 5 through R56 to +12 V). */
#include <stdio.h>
#include <string.h>

#include "blocks/udn5713m/udn5713m.h"
#include "links/chip_pins.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static block_t *u;
static port_t *p;

/* The board's nets as the chip's pins see them. */
static void board(bool vcc, bool gnd, drive_t strobe, drive_t a1, drive_t a2, drive_t k) {
    p->in[UDN_VCC] = vcc ? DRIVE(S_SUPPLY, 1) : DRV_Z;
    p->in[UDN_GND] = gnd ? DRIVE(S_SUPPLY, 0) : DRV_Z;
    p->in[UDN_STROBE] = strobe;
    p->in[UDN_1A] = a1;
    p->in[UDN_2A] = a2;
    p->in[UDN_K] = k;
    p->in[UDN_1Y] = p->in[UDN_2Y] = DRIVE(S_RES, 1);   /* the coils from +12 V */
    UDN5713M_BLOCK.settle(u);
}
#define R56 DRIVE(S_RES, 1)                             /* 47 ohm to +12 V */

int main(void) {
    u = udn5713m_create();
    p = &u->ports[0];
    CHECK(p->npins == 8 && !strcmp(p->family, "pins-dip8"));

    /* OR driver: Y sinks only with STROBE and A both low (Von column: 0.8 V on both inputs) */
    const drive_t L = DRV_LO, H = DRV_HI;
    struct { drive_t s, a; bool sink; } tt[] = { { L, L, true }, { L, H, false }, { H, L, false }, { H, H, false } };
    for (int i = 0; i < 4; i++) {
        board(true, true, tt[i].s, tt[i].a, tt[i].a, R56);
        CHECK((p->out[UDN_1Y] == DRV_LO) == tt[i].sink);
        CHECK((p->out[UDN_2Y] == DRV_LO) == tt[i].sink);
        CHECK(tt[i].sink || p->out[UDN_1Y] == DRV_Z);
    }
    /* the two drivers are independent apart from STROBE */
    board(true, true, L, L, H, R56);
    CHECK(p->out[UDN_1Y] == DRV_LO && p->out[UDN_2Y] == DRV_Z);
    board(true, true, L, H, L, R56);
    CHECK(p->out[UDN_1Y] == DRV_Z && p->out[UDN_2Y] == DRV_LO);
    /* the 1050 in reset: U11 pin 10 high on STROBE turns every phase off */
    board(true, true, H, L, L, R56);
    CHECK(p->out[UDN_1Y] == DRV_Z && p->out[UDN_2Y] == DRV_Z);
    /* open inputs read high: off */
    board(true, true, DRV_Z, DRV_Z, DRV_Z, R56);
    CHECK(p->out[UDN_1Y] == DRV_Z && p->out[UDN_2Y] == DRV_Z);
    board(true, true, L, DRV_Z, L, R56);
    CHECK(p->out[UDN_1Y] == DRV_Z && p->out[UDN_2Y] == DRV_LO);
    /* unpowered: no base drive, nothing sinks */
    board(false, true, L, L, L, R56);
    CHECK(p->out[UDN_1Y] == DRV_Z && p->out[UDN_2Y] == DRV_Z);
    board(true, false, L, L, L, R56);
    CHECK(p->out[UDN_1Y] == DRV_Z && p->out[UDN_2Y] == DRV_Z);
    /* inputs and supplies are never driven by the chip */
    board(true, true, L, L, L, R56);
    CHECK(p->out[UDN_STROBE] == DRV_Z && p->out[UDN_1A] == DRV_Z && p->out[UDN_2A] == DRV_Z && p->out[UDN_K] == DRV_Z);

    /* turning off with the clamp held up by R56: no unclamped kick */
    board(true, true, L, L, L, R56);
    board(true, true, L, H, H, R56);
    CHECK(udn5713m_kicks(u) == 0);
    /* R56 open: each turn-off is an unclamped kick */
    board(true, true, L, L, L, DRV_Z);
    board(true, true, L, H, L, DRV_Z);
    CHECK(udn5713m_kicks(u) == 1);
    board(true, true, H, H, H, DRV_Z);
    CHECK(udn5713m_kicks(u) == 2);
    /* pin 5 shorted to ground: the diodes drag both outputs low even with the drivers off */
    board(true, true, H, H, H, DRIVE(S_SUPPLY, 0));
    CHECK(p->out[UDN_1Y] == DRIVE(S_RES, 0) && p->out[UDN_2Y] == DRIVE(S_RES, 0));

    UDN5713M_BLOCK.destroy(u);
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
