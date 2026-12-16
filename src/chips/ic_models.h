/* ic_models.h - pin-level IC and passive component models for the Atari 800:
 *   - TTL glue: 74LS00, 74LS02, 74LS09 (OC), 74LS10, 74LS32, 74LS42, 74LS74,
 *               74LS138, 74LS158, 74LS243, 74LS244
 *   - CMOS:     CD4050B (hex buffer), CD4051B (8-ch analog multiplexer)
 *   - Memories: 4116 (16K x 1 DRAM), 2332_HI / 2332_LO (4K OS ROMs),
 *               2316_MATH (2K Floating Point ROM)
 *   - Passives: pull-ups, pull-downs, delay lines, POR RC, crystal X101 */
#ifndef IC_MODELS_H
#define IC_MODELS_H

#include "net_sim.h"
#include <stddef.h>

typedef struct {
    const char *name;
    /* Space-separated "PINNAME:K" for pins 1..N:
     *   T  TTL input, re-evaluated on change (floating reads 1)
     *   M  MOS input, re-evaluated on change (floating reads held charge)
     *   m  MOS/TTL input sampled only at clock edges / commit
     *   O  output
     *   B  bidirectional MOS pin sampled by core
     *   X  bidirectional pin re-evaluated on change
     *   P  power supply pin (VCC, VDD, VBB, GND, VSS)
     *   S  analog/transceiver switch pin (re-evaluated on any drive change) */
    const char *pins;
    part_eval_fn eval, commit, reset;
    size_t state_size;
    int tech;
} ic_type_t;

extern const ic_type_t IC_74LS00, IC_74LS02, IC_74LS09, IC_74LS10, IC_74LS32;
extern const ic_type_t IC_74LS42, IC_74LS74, IC_74LS138, IC_74LS158;
extern const ic_type_t IC_74LS243, IC_74LS244;
extern const ic_type_t IC_CD4050, IC_CD4051;
extern const ic_type_t IC_4116;
extern const ic_type_t IC_ROM_4K_HI, IC_ROM_4K_LO, IC_ROM_2K_HI;
extern const ic_type_t IC_REG_7805, IC_REG_78M12, IC_REG_7812, IC_REG_NEG5;
extern const ic_type_t IC_CA1458, IC_RF_MOD, IC_VID_MIX;
extern const ic_type_t IC_CD4011, IC_CD4013, IC_CD4069, IC_CD4077, IC_NPN, IC_PNP, IC_CA3086;
extern const ic_type_t IC_74LS07, IC_XC6220, IC_NFET, IC_PFET;
/* Apple II parts (ic_models_a2.c) */
extern const ic_type_t IC_74LS04, IC_74LS11, IC_74LS20, IC_74LS86, IC_74LS139, IC_74LS151, IC_74LS153,
                       IC_74LS251, IC_74LS257, IC_74LS283, IC_8T97, IC_74LS161, IC_74LS166, IC_74LS174,
                       IC_74LS175, IC_74LS194, IC_74LS195, IC_74LS259;
/* 800XL parts (ic_models_xl.c) */
extern const ic_type_t IC_74LS08, IC_74LS14, IC_74LS51, IC_74LS375, IC_DELAY_C060472;
extern const ic_type_t IC_MMU_C061618, IC_4164, IC_ROM_16K, IC_ROM_8K;

/* The MMU's selects for an address (XL_SEL_* bits set where the output is active). The inputs
 * are the levels on the MMU's pins: map = /MAP (PB7), romen = REN (PB0), ben = /BE (PB1),
 * ref = /REF, mpd = /MPD. */
enum { XL_SEL_S4 = 1, XL_SEL_S5 = 2, XL_SEL_BASIC = 4, XL_SEL_IO = 8, XL_SEL_OS = 16, XL_SEL_CI = 32 };
uint8_t xl_mmu_decode(uint16_t addr, bool map, bool rd4, bool rd5, bool romen, bool ref, bool ben, bool mpd);

void ic_bind_type(net_sim_t *s, int part_idx, const ic_type_t *type);
/* Level a transistor base sees: 1 or 0 while driven at need_strength or more, else -1. */
int base_drive(net_sim_t *s, sim_part_t *p, int number, int need_strength);
unsigned ic_read_bus(net_sim_t *s, sim_part_t *p, const int *pins, int n);
void ic_drive_bus(net_sim_t *s, sim_part_t *p, const int *pins, int n, unsigned v, bool enable);

static inline void ic_drive_bus_cached(net_sim_t *s, sim_part_t *p, const int *pins, int n,
                                       unsigned v, bool enable, int32_t *cache) {
    int32_t key = enable ? (int32_t)v + 1 : -1;
    if (*cache == key) return;
    *cache = key;
    ic_drive_bus(s, p, pins, n, v, enable);
}

/* Mask ROM state. */
typedef struct {
    const uint8_t *data;
    int32_t out_cache;
} rom_chip_state_t;

/* 4116 16K x 1 DRAM state (128 rows x 128 cols). */
typedef struct {
    uint8_t cells[16384];
    uint8_t row, col;
    uint8_t ras_prev, cas_prev;
    uint8_t out_en, out_bit;
} dram4116_state_t;

/* 4164 64K x 1 DRAM state (256 rows x 256 cols). */
typedef struct {
    uint8_t cells[65536];
    uint8_t row, col;
    uint8_t ras_prev, cas_prev;
    uint8_t out_en, out_bit;
} dram4164_state_t;

/* 74LS74 dual D flip-flop state. */
typedef struct {
    uint8_t q[2], nq[2];
    uint8_t clk_prev[2];
} ls74_state_t;

/* Passive two-terminal element models. */
enum {
    PASSIVE_NONE = 0,
    PASSIVE_PULLUP,
    PASSIVE_PULLDOWN,
    PASSIVE_LINK,
    PASSIVE_DELAY,      /* 1-step RC/LC propagation delay from pin 1 to pin 2 */
    PASSIVE_POR,        /* Power-on reset RC network: holds pin 2 low for ~40ms */
};

typedef struct {
    int kind;
    int pin_a, pin_b;
    uint8_t delayed;
    uint64_t por_until;
} passive_state_t;

void passive_configure(net_sim_t *s, int part_idx, int kind, int signal_pin, int other_pin);

#endif
