/* logic.h - logic analyzer: records the system bus and up to 16 probed pins once per machine
 * cycle (at PHI2), with an edge or bus-address trigger, and decodes serial bytes from the record.
 *
 * At pin level a channel is the level on its net. On the fast path the netlist is not stepped, so
 * a channel is taken from the chip model that drives that net (bus, R/W, IRQ, SIO, PIA ports);
 * a channel with no such model is recorded as unknown, never guessed. */
#ifndef LOGIC_H
#define LOGIC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LA_CH     16
#define LA_DEPTH  (1u << 19)          /* cycles kept: about 0.29 s at 1.79 MHz */

enum { LA_OFF, LA_RUN, LA_ARMED, LA_TRIGGERED, LA_DONE };
enum { LT_NONE, LT_FALL, LT_RISE, LT_EDGE, LT_ADDR };

/* bus record flags */
enum { LB_READ = 1, LB_DMA = 2, LB_SYNC = 4, LB_IRQ = 8, LB_NMI = 16, LB_FAST = 32,
       LB_VBL = 64,       /* ANTIC is in vertical blank (scan lines 248-261) */
       LB_WSYNC = 128 };  /* the CPU is held on WSYNC */

typedef struct {
    uint16_t addr;
    uint8_t  data;
    uint8_t  flags;
} la_bus_t;

/* What the fast path knows about a probed net (see logic_source). */
enum {
    LS_NONE = 0,
    LS_A0 = 1,            /* LS_A0 + n: system address bit n */
    LS_D0 = 17,           /* LS_D0 + n: data bit n */
    LS_RW = 25, LS_SYNC, LS_IRQ, LS_NMI, LS_HALT,
    LS_SIO_IN, LS_SIO_OUT, LS_SIO_CMD, LS_SIO_PROCEED, LS_SIO_MOTOR,
    LS_PA0 = 40,          /* LS_PA0 + n: PIA port A input bit n */
    LS_PB0 = 48,
    LS_GND = 56, LS_VCC
};

typedef struct {
    int      state;
    int      nch;
    int      pin[LA_CH];
    int      src[LA_CH];                  /* LS_* for the fast path */
    la_bus_t *bus;                        /* LA_DEPTH records */
    uint16_t *lev, *unk;                  /* channel levels; bit set in unk = unknown/floating */
    uint64_t wr;                          /* samples written since start */
    uint64_t cycle0;                      /* machine cycle of sample 0 */
    int      trig_kind, trig_ch, trig_rw; /* trig_rw: -1 any, 1 read, 0 write */
    uint16_t trig_addr;
    uint64_t trig_at;                     /* sample index of the trigger */
    uint32_t post;                        /* samples kept after the trigger */
    uint16_t prev_lev, prev_unk;
    double   cycle_ns;                    /* length of a machine cycle, for the VCD's times */
} logic_t;

/* Fast-path signal values for one cycle. */
typedef struct {
    uint8_t sio_in, sio_out, sio_cmd, sio_proceed, sio_motor, pa, pb;
} logic_fast_t;

struct atari800;

void logic_free(logic_t *la);
/* Start recording: LA_RUN rolls until stopped; LA_ARMED stops after the trigger plus post. */
bool logic_start(logic_t *la, int mode, uint64_t now_cycle);
void logic_stop(logic_t *la);
/* Probe channels (pin indices into sim.pins); sources are worked out by logic_source. */
int  logic_add_pin(struct atari800 *a, int pin);
void logic_remove_channel(struct atari800 *a, int ch);
int  logic_source(const struct atari800 *a, int pin);

static inline bool logic_recording(const logic_t *la) {
    return la->state == LA_RUN || la->state == LA_ARMED || la->state == LA_TRIGGERED;
}
/* Called by the board once per cycle while recording. */
void logic_sample(struct atari800 *a, la_bus_t b, const logic_fast_t *fs, bool fast);

/* Samples held: [first, wr). */
static inline uint64_t logic_first(const logic_t *la) {
    return la->wr > LA_DEPTH ? la->wr - LA_DEPTH : 0;
}
static inline uint32_t logic_ix(uint64_t s) { return (uint32_t)(s & (LA_DEPTH - 1)); }

/* Serial decoding of one channel (idle high, start bit low, 8 data bits LSB first, 1 stop bit).
 * bit = cycles per bit (93.2 at 19200 baud). Returns the number of bytes found. */
typedef struct {
    uint64_t start, end;     /* sample index of the start bit edge and end of the stop bit */
    uint8_t  value;
    bool     framing_ok;
} logic_byte_t;
int logic_uart(const logic_t *la, int ch, uint64_t from, uint64_t to, double bit,
               logic_byte_t *out, int max);

/* The record as a VCD file (for PulseView, GTKWave): bus, CPU lines and the probed channels, named
 * by names[]. Returns a malloc'd buffer and its length in *len, or NULL. */
char *logic_vcd(const logic_t *la, const char *const *names, size_t *len);

/* Name an SIO command frame (device, command, aux): "D1: READ SECTOR 1". */
void logic_sio_frame_name(const uint8_t *f, char *out, int outlen);

#endif
