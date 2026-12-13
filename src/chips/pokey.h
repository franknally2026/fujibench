/* pokey.h - Atari CO12294 POKEY custom chip (A101 on Atari 800 Motherboard).
 *
 * Implements at pin level:
 *   - 6-bit keyboard scan counter (/K0../K5 pins 23..18) + /KR1 (pin 25) &
 *     /KR2 (pin 16) key/modifier/break sensing, 2-scan debounce, KBCODE,
 *     STIMER/SKCTL, keyboard & BREAK interrupts;
 *   - 4 programmable timer channels (AUDF1..4, AUDC1..4, AUDCTL: 64 kHz,
 *     15 kHz, 1.79 MHz, 16-bit linked pairs 1+2 and 3+4) & timer IRQs 1/2/4;
 *   - 17-bit / 9-bit polynomial LFSR for RANDOM ($D20A) and audio synthesis;
 *   - 8 paddle potentiometer scan counters (POT0..POT7, ALLPOT, POTGO);
 *   - Serial I/O port (SERIN, SEROUT, SKSTAT, IRQST bit 3/4/5). */
#ifndef POKEY_H
#define POKEY_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    /* Write registers */
    uint8_t audf[4];
    uint8_t audc[4];
    uint8_t audctl;
    uint8_t irqen;
    uint8_t skctl;

    /* Read registers */
    uint8_t kbcode;
    uint8_t irqst;      /* active-LOW interrupt status bits (1 = inactive, 0 = asserted) */
    uint8_t skstat;     /* active-LOW status: bit2=key held, bit3=shift held, bit1=busy */
    uint8_t pot[8];
    uint8_t allpot;
    uint8_t serin;

    /* Timers & prescalers */
    uint8_t div64_cnt;  /* /28 -> ~63.92 kHz */
    uint8_t div15_cnt;  /* /114 -> ~15.70 kHz */
    uint8_t cnt[4];     /* 8-bit countdown counters */
    /* Delay lines, shifted left once per machine cycle: bit n set = the event happened n cycles
     * ago. ufl holds each counter's underflows (output pulse at age 3, IRQST at age 4, serial
     * port clocks at age 6), stimer the STIMER strobe (reload at age 3), resync the two-tone
     * resync of timers 1+2 (age 2). ufl packs the four counters' lines, counter n in byte n. */
    uint32_t ufl;
    uint8_t stimer;
    uint8_t resync;
    uint8_t out_ff[4];
    uint8_t irq_out;    /* bit n set = an enabled IRQST bit was low n cycles ago */

    /* Noise generators: three XNOR shift registers shifting one bit per machine cycle.
     * poly holds the 9/17-bit register as RANDOM sees it (inverted from the register and the
     * audio circuits): new bits enter at bit 16 and shift right, RANDOM is bits 8-15 next to the
     * input, and the register ends at bit 8 (9-bit mode, AUDCTL bit 7) or runs on through the
     * eight extra bits to bit 0. poly4 and poly5 are the 4- and 5-bit registers. */
    uint32_t poly;
    uint8_t  poly4;
    uint8_t  poly5;

    /* Keyboard scanner (clocked at 15.7 kHz = once per scanline / 114 PHI2 cycles) */
    uint8_t kscan;          /* 6-bit counter 0..63 -> drives /K0../K5 */
    uint8_t kb_last;        /* latched candidate key code for 2-scan debounce */
    uint8_t kb_state;       /* 0=idle, 1=verifying press, 2=holding key, 3=verifying release */
    bool    break_prev;

    /* Potentiometer scan */
    bool     pot_scanning;
    uint8_t  pot_tick;
    uint8_t  pot_target[8]; /* external paddle position 0..228 (228 = unattached / max) */

    /* Serial port (SOD pin 28, SID pin 24). Each shift register is clocked by its own
     * divide-by-two flip-flop on the selected timer's output: the output shifter acts on its
     * rising edges, the input shifter on its falling edges. */
    uint8_t  serout;        /* SEROUT register */
    bool     serout_valid;  /* SEROUT holds a byte not yet loaded into the shifter */
    uint16_t sout_shift;    /* output shifter: bits still to send, LSB next */
    uint8_t  sout_bits;     /* bit cells left in the frame, the current one included; 0 = idle */
    uint8_t  sout_data;     /* bit the output shifter presents */
    uint8_t  sout_clk;      /* output clock flip-flop */
    uint8_t  two_tone;      /* two-tone output flip-flop */
    uint8_t  sod_level;     /* SOD pin */

    uint16_t sin_shift;     /* input shifter */
    uint8_t  sin_bits;      /* bits shifted in so far; 0 = waiting for a start bit */
    uint8_t  sin_clk;       /* input clock flip-flop */
    uint8_t  sid;           /* SID pin as last clocked */

    /* Bus drive state */
    bool     out_en;
    uint8_t  out_data;
} pokey_t;

void    pokey_init(pokey_t *pk);
void    pokey_reset(pokey_t *pk);
/* Advance POKEY by one PHI2 clock cycle; kr1 and kr2 are pin levels (1=high, 0=low). */
void    pokey_phi2_tick(pokey_t *pk, int kr1, int kr2, int sid_pin);
uint8_t pokey_read(const pokey_t *pk, uint8_t addr);
void    pokey_write(pokey_t *pk, uint8_t addr, uint8_t data);
bool    pokey_irq_asserted(const pokey_t *pk);
/* Compute instantaneous 4-channel mixed POKEY audio DAC level (0..60). */
int     pokey_audio_level(const pokey_t *pk);

#endif
