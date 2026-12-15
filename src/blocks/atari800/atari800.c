/* atari800.c - modular Atari 800 motherboard + plug-in cards simulation.
 *
 * HOW TIME AND CLOCKS MOVE ON THE ATARI 800
 *
 * Everything begins at the 3.579545 MHz NTSC colorburst crystal X101 on the
 * motherboard, routed through J101 pin C ("OSC") to GTIA pin 28 ("OSC").
 * GTIA buffers OSC out on pin 29 ("FPHI0", 3.58 MHz) to ANTIC pin 35 AND to
 * both clock inputs (pins 3 and 11) of Z302 (74LS74) on the CPU card.
 *
 * Each 1.7897725 MHz machine cycle equals TWO periods of the 3.58 MHz OSC
 * (four half-periods: OSC=1, OSC=0, OSC=1, OSC=0):
 *
 *   Step 0 (PHI1 start, OSC rises 0->1):
 *     - GTIA drives FPHI0 high -> Z302 (74LS74) clocks on rising edge.
 *     - Z302 FF2 outputs PHI1=1, PHI2=0; ANTIC outputs PHI0=0 -> Z301C/D -> 6502 PHI0=0.
 *     - ANTIC drives /HALT=0 (if stealing this cycle for DMA or Refresh),
 *       disabling Z303/Z304 (74LS244) so ANTIC drives A0..A15 (and /REF=0 on refresh);
 *       otherwise /HALT=1 -> Z301A/B pulls CPU_BE_N=0 -> Z303/Z304 drive 6502 A0..A15.
 *     - Personality Z402B sees PHI1=1 and delayed PHI2=1 -> RASTIME=0 briefly (/RAS=1 precharge).
 *     - ANTIC puts first color-clock pixel symbol on AN0..AN2 -> GTIA renders 2 hires pixels.
 *
 *   Step 1 (PHI1 mid, OSC falls 1->0):
 *     - Delayed PHI2 (through R403 LC delay) falls to 0.
 *     - Personality Z402B (`NAND(PHI1=1, dly_PHI2=0)`) drives RASTIME=1.
 *     - Selected 16K RAM card Z501C drives /RAS=0 while MUX_SEL is still 1 (B inputs = A0..A6),
 *       so all eight 4116 DRAMs latch the 7-bit ROW address.
 *
 *   Step 2 (PHI2 start, OSC rises 0->1):
 *     - Delayed /RAS (through R501) pulls MUX_SEL=0 on the selected RAM card ->
 *       74LS158s switch to A inputs (column address A7..A13).
 *     - GTIA drives FPHI0 high -> ANTIC drives PHI0=1 -> Z301C/D drives 6502 PHI0=1
 *       AND presets Z302 FF2 (/PR2=0 -> wait: Z302 clocks PHI1=0, PHI2=1).
 *     - Selected RAM card Z504 3Y (`!PHI2`) pulls /CAS=0. On reads, 4116s latch column
 *       and output DOUT0..7 through Z502 (74LS244) onto D0..D7.
 *     - CPU (on write cycles) drives D0..D7; Z105/Z106 (74LS243) forward data between
 *       D0..D7 and MD0..MD7 as commanded by Z402A/Z403 (/GBA, GBA) on Personality card.
 *     - ANTIC puts second color-clock pixel symbol on AN0..AN2 -> GTIA renders 2 hires pixels.
 *
 *   Step 3 (PHI2 late, OSC falls 1->0):
 *     - Delayed PHI2 rises to 1 -> Personality Z402C (`NAND(PHI2=1, dly_PHI2=1)`) pulls
 *       /WRITIME=0. On write cycles (`R/W_EARLY=0`), Motherboard Z102C/D pull R/W_LATE=0,
 *       performing the 4116 DRAM late-write.
 *     - At end of PHI2, LSI register writes/reads (ANTIC, GTIA, POKEY, PIA) commit,
 *       POKEY steps one PHI2 clock, and 6502 (or ANTIC DMA) samples D0..D7. */

#include "blocks/atari800/atari800.h"
#include "links/chip_socket.h"
#include "links/flying_lead.h"
#include "bench_cart.h"
#include "bench.h"
#include "atari800_roms.h"
#include "graph/state.h"
#include "net_sim_state.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

/* Datasheet pin lists for the LSI chips */
static const int cpu6502_addr_pins[16] = { 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 22, 23, 24, 25 };
static const int cpu6502_data_pins[8]  = { 33, 32, 31, 30, 29, 28, 27, 26 };

static const int antic_addr_pins[16]   = { 13, 12, 11, 10, 28, 27, 26, 25, 24, 23, 16, 22, 17, 18, 19, 20 };
static const int antic_data_pins[8]    = { 30, 31, 32, 33, 40, 39, 38, 37 };

static const int gtia_addr_pins[5]     = { 2, 1, 40, 39, 38 };
static const int gtia_data_pins[8]     = { 7, 6, 5, 4, 37, 36, 35, 34 };

static const int pokey_addr_pins[4]    = { 36, 35, 34, 33 };
static const int pokey_data_pins[8]    = { 38, 39, 40, 2, 3, 4, 5, 6 };
static const int pokey_k_pins[6]       = { 23, 22, 21, 20, 19, 18 };

static const int pia_rs_pins[2]        = { 36, 35 };
static const int pia_data_pins[8]      = { 33, 32, 31, 30, 29, 28, 27, 26 };
static const int pia_pa_pins[8]        = { 2, 3, 4, 5, 6, 7, 8, 9 };
static const int pia_pb_pins[8]        = { 10, 11, 12, 13, 14, 15, 16, 17 };


/* ------------------------------------------------------------------------ */
/* Board Part Definitions & Metadata                                         */
/* ------------------------------------------------------------------------ */

typedef struct {
    const char *ref;
    const ic_type_t *type;
    const char *label;
    int role;
    const char *info;
    const char *detail;
} part_meta_t;

/* Forward declarations for LSI IC descriptors */
static const ic_type_t IC_6502B, IC_ANTIC, IC_GTIA, IC_POKEY, IC_PIA6520;

static const part_meta_t board_parts[] = {
    /* CPU Card (CA017173) */
    { "A303", &IC_6502B,      "6502B",  ROLE_CPU,    "MPU 1.79MHz\nCPU Card",       "6502B microprocessor (CO14377)" },
    { "A302", &IC_ANTIC,      "ANTIC",  ROLE_CUSTOM, "CO12296\n$D400-$D4FF",        "ANTIC display list DMA & NMI/refresh processor" },
    { "A301", &IC_GTIA,       "GTIA",   ROLE_CUSTOM, "CO14805\n$D000-$D0FF",        "GTIA color/luminance, player-missile & console switches" },
    { "Z301", &IC_74LS02,     "NOR",    ROLE_GLUE,   "74LS02\nPHI0 & /BE",          "Quad 2-input NOR: PHI0 buffer & address bus enable" },
    { "Z302", &IC_74LS74,     "CLK",    ROLE_CLOCK,  "74LS74\nPHI1 / PHI2",         "Dual D flip-flop: system PHI1 / PHI2 clock generator" },
    { "Z303", &IC_74LS244,    "ABUF_L", ROLE_GLUE,   "74LS244\nA0-A7",              "Octal tri-state buffer: 6502 A0-A7 onto backplane" },
    { "Z304", &IC_74LS244,    "ABUF_H", ROLE_GLUE,   "74LS244\nA8-A15",             "Octal tri-state buffer: 6502 A8-A15 onto backplane" },

    /* 10K ROM Personality Card (CA014803) */
    { "A401", &IC_ROM_4K_HI,  "OS_F",   ROLE_ROM,    "CO14599 4K\n$F000-$FFFF",     "OS ROM F (high 4K kernel & vectors)" },
    { "A403", &IC_ROM_4K_LO,  "OS_E",   ROLE_ROM,    "CO12499 4K\n$E000-$EFFF",     "OS ROM E (CIO, SIO, editor, screen & font)" },
    { "A402", &IC_ROM_2K_HI,  "MATH",   ROLE_ROM,    "CO12399 2K\n$D800-$DFFF",     "Floating-Point Math Pack ROM (2K)" },
    { "Z401", &IC_74LS138,    "IODEC",  ROLE_GLUE,   "74LS138\n$D000-$D7FF",        "3-to-8 I/O chip-select decoder (GTIA, POKEY, PIA, ANTIC)" },
    { "Z402", &IC_74LS00,     "NAND",   ROLE_GLUE,   "74LS00\nRAS/WRITIME",         "Quad NAND: /GBA, RASTIME & /WRITIME generator" },
    { "Z403", &IC_74LS09,     "OC_AND", ROLE_GLUE,   "74LS09 OC\nGBA",              "Quad open-collector AND: peripheral bus transceiver control" },

    /* Motherboard (CA014829) */
    { "A101", &IC_POKEY,      "POKEY",  ROLE_CUSTOM, "CO12294\n$D200-$D2FF",        "POKEY 4-ch audio, timers, keyboard scan, pots & SIO UART" },
    { "A102", &IC_PIA6520,    "PIA",    ROLE_CPU,    "6520 PIA\n$D300-$D3FF",       "6520 Peripheral Interface Adapter (4 controller ports & SIO ctl)" },
    { "Z101", &IC_74LS42,     "MMAP",   ROLE_GLUE,   "74LS42\n8K Blocks",           "BCD-to-decimal decoder: 8K memory map selects /S0..S7" },
    { "Z102", &IC_74LS32,     "OR",     ROLE_GLUE,   "74LS32\nCART/RWLATE",         "Quad OR: cartridge RAM-disable & DRAM late-write strobes" },
    { "Z103", &IC_CD4051,     "KB_ROW", ROLE_GLUE,   "CD4051\nKey Out",             "8-channel CMOS mux: keyboard row driver (/K3..K5)" },
    { "Z104", &IC_CD4051,     "KB_COL", ROLE_GLUE,   "CD4051\nKey In",              "8-channel CMOS mux: keyboard column sense (/K0..K2 -> /KR1)" },
    { "Z105", &IC_74LS243,    "DBUF_A", ROLE_GLUE,   "74LS243\nD1,D2,D4,D5",        "Quad bus transceiver isolating CPU/RAM bus from ROM/I/O bus" },
    { "Z106", &IC_74LS243,    "DBUF_B", ROLE_GLUE,   "74LS243\nD0,D3,D6,D7",        "Quad bus transceiver isolating CPU/RAM bus from ROM/I/O bus" },
    { "A103", &IC_CD4050,     "BUF",    ROLE_GLUE,   "CD4050\nPOR & LUM",           "Hex CMOS buffer: power-on reset & video luminance/sync" },
    { "A104", &IC_CA1458,     "OPAMP",  ROLE_GLUE,   "CA1458\nAUD & CHROMA",        "Dual op-amp (+12V): monitor audio summer & NTSC chroma buffer" },
    { "Q102", &IC_VID_MIX,    "VIDSUM", ROLE_GLUE,   "Q102/R116\nLUM+SYNC",         "Composite video & luminance resistor ladder + emitter follower" },

    /* Power Supply / Side Board (CA014804, Figures 2-7 & 2-8) */
    { "A202",  &IC_REG_7805,  "7805",   ROLE_CLOCK,  "+5V REG\nLM7805",             "Main +5V linear regulator powering TTL/NMOS/CMOS logic" },
    { "A201",  &IC_REG_78M12, "78M12",  ROLE_CLOCK,  "+12V REG\nLM78M12",           "+12V linear regulator powering 4116 DRAM VDD, GTIA DEL & A104" },
    { "CR201", &IC_REG_NEG5,  "-5V",    ROLE_CLOCK,  "-5V BIAS\n1N751A",            "-5V Zener bias supply powering 4116 DRAM VBB substrate rail" },
    { "A203",  &IC_RF_MOD,    "RF_MOD", ROLE_CUSTOM, "UM1285-8\nCH2/CH3 RF",        "ASTEC VHF TV RF modulator (Channel 2 / Channel 3)" },

    /* Left Cartridge PCB (CA014092, plugged into J109: Altirra BASIC / 8K-16K ROM Cart) */
    { "LC_U1", &IC_ROM_4K_HI, "CART_B", ROLE_ROM,    "2332 4K HI\n$B000-$BFFF",     "Left Cartridge upper 4K ROM ($B000-$BFFF: BASIC kernel & math)" },
    { "LC_U2", &IC_ROM_4K_LO, "CART_A", ROLE_ROM,    "2332 4K LO\n$A000-$AFFF",     "Left Cartridge lower 4K ROM ($A000-$AFFF: BASIC parser & tokens)" },
    { "LC_U3", &IC_ROM_4K_HI, "CART_9", ROLE_ROM,    "2332 4K\n$9000-$9FFF",        "Left Cartridge 16K bank ($9000-$9FFF; unpopulated on 8K carts)" },
    { "LC_U4", &IC_ROM_4K_LO, "CART_8", ROLE_ROM,    "2332 4K\n$8000-$8FFF",        "Left Cartridge 16K bank ($8000-$8FFF; unpopulated on 8K carts)" },

    /* 16K RAM Card Slot 1 ($0000-$3FFF) */
    { "S1_Z501", &IC_74LS10,  "NAND3",  ROLE_GLUE,   "74LS10\nRAS & OE",            "Slot 1 triple 3-in NAND: /RAS & 74LS244 /OE" },
    { "S1_Z503", &IC_74LS158, "MUX_H",  ROLE_GLUE,   "74LS158\nRow/Col H",          "Slot 1 inverting address mux (A3..6 / A10..13)" },
    { "S1_Z504", &IC_74LS158, "MUX_L",  ROLE_GLUE,   "74LS158\nRow/Col+/CAS",       "Slot 1 inverting address mux (A0..2 / A7..9) & /CAS" },
    { "S1_Z502", &IC_74LS244, "DOUT",   ROLE_GLUE,   "74LS244\nD0-D7 Out",          "Slot 1 DRAM data output buffer" },
    { "S1_Z505", &IC_4116,    "R1_D7",  ROLE_RAM,    "4116 bit 7\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 7)" },
    { "S1_Z506", &IC_4116,    "R1_D6",  ROLE_RAM,    "4116 bit 6\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 6)" },
    { "S1_Z507", &IC_4116,    "R1_D5",  ROLE_RAM,    "4116 bit 5\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 5)" },
    { "S1_Z508", &IC_4116,    "R1_D4",  ROLE_RAM,    "4116 bit 4\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 4)" },
    { "S1_Z509", &IC_4116,    "R1_D3",  ROLE_RAM,    "4116 bit 3\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 3)" },
    { "S1_Z510", &IC_4116,    "R1_D2",  ROLE_RAM,    "4116 bit 2\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 2)" },
    { "S1_Z511", &IC_4116,    "R1_D1",  ROLE_RAM,    "4116 bit 1\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 1)" },
    { "S1_Z512", &IC_4116,    "R1_D0",  ROLE_RAM,    "4116 bit 0\n$0000-$3FFF",     "Slot 1 4116 DRAM (16Kx1, data bit 0)" },

    /* 16K RAM Card Slot 2 ($4000-$7FFF) */
    { "S2_Z501", &IC_74LS10,  "NAND3",  ROLE_GLUE,   "74LS10\nRAS & OE",            "Slot 2 triple 3-in NAND: /RAS & 74LS244 /OE" },
    { "S2_Z503", &IC_74LS158, "MUX_H",  ROLE_GLUE,   "74LS158\nRow/Col H",          "Slot 2 inverting address mux (A3..6 / A10..13)" },
    { "S2_Z504", &IC_74LS158, "MUX_L",  ROLE_GLUE,   "74LS158\nRow/Col+/CAS",       "Slot 2 inverting address mux (A0..2 / A7..9) & /CAS" },
    { "S2_Z502", &IC_74LS244, "DOUT",   ROLE_GLUE,   "74LS244\nD0-D7 Out",          "Slot 2 DRAM data output buffer" },
    { "S2_Z505", &IC_4116,    "R2_D7",  ROLE_RAM,    "4116 bit 7\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 7)" },
    { "S2_Z506", &IC_4116,    "R2_D6",  ROLE_RAM,    "4116 bit 6\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 6)" },
    { "S2_Z507", &IC_4116,    "R2_D5",  ROLE_RAM,    "4116 bit 5\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 5)" },
    { "S2_Z508", &IC_4116,    "R2_D4",  ROLE_RAM,    "4116 bit 4\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 4)" },
    { "S2_Z509", &IC_4116,    "R2_D3",  ROLE_RAM,    "4116 bit 3\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 3)" },
    { "S2_Z510", &IC_4116,    "R2_D2",  ROLE_RAM,    "4116 bit 2\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 2)" },
    { "S2_Z511", &IC_4116,    "R2_D1",  ROLE_RAM,    "4116 bit 1\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 1)" },
    { "S2_Z512", &IC_4116,    "R2_D0",  ROLE_RAM,    "4116 bit 0\n$4000-$7FFF",     "Slot 2 4116 DRAM (16Kx1, data bit 0)" },

    /* 16K RAM Card Slot 3 ($8000-$BFFF) */
    { "S3_Z501", &IC_74LS10,  "NAND3",  ROLE_GLUE,   "74LS10\nRAS & OE",            "Slot 3 triple 3-in NAND: /RAS & 74LS244 /OE" },
    { "S3_Z503", &IC_74LS158, "MUX_H",  ROLE_GLUE,   "74LS158\nRow/Col H",          "Slot 3 inverting address mux (A3..6 / A10..13)" },
    { "S3_Z504", &IC_74LS158, "MUX_L",  ROLE_GLUE,   "74LS158\nRow/Col+/CAS",       "Slot 3 inverting address mux (A0..2 / A7..9) & /CAS" },
    { "S3_Z502", &IC_74LS244, "DOUT",   ROLE_GLUE,   "74LS244\nD0-D7 Out",          "Slot 3 DRAM data output buffer" },
    { "S3_Z505", &IC_4116,    "R3_D7",  ROLE_RAM,    "4116 bit 7\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 7)" },
    { "S3_Z506", &IC_4116,    "R3_D6",  ROLE_RAM,    "4116 bit 6\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 6)" },
    { "S3_Z507", &IC_4116,    "R3_D5",  ROLE_RAM,    "4116 bit 5\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 5)" },
    { "S3_Z508", &IC_4116,    "R3_D4",  ROLE_RAM,    "4116 bit 4\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 4)" },
    { "S3_Z509", &IC_4116,    "R3_D3",  ROLE_RAM,    "4116 bit 3\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 3)" },
    { "S3_Z510", &IC_4116,    "R3_D2",  ROLE_RAM,    "4116 bit 2\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 2)" },
    { "S3_Z511", &IC_4116,    "R3_D1",  ROLE_RAM,    "4116 bit 1\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 1)" },
    { "S3_Z512", &IC_4116,    "R3_D0",  ROLE_RAM,    "4116 bit 0\n$8000-$BFFF",     "Slot 3 4116 DRAM (16Kx1, data bit 0)" },
};
#define N_BOARD_PARTS ((int)(sizeof(board_parts) / sizeof(board_parts[0])))

typedef struct { const char *ref, *name, *pins; } conn_meta_t;

/* The 800XL board (atari800xl.c, compiled at the end of this file). */
static const part_meta_t *xl_find_meta(const atari800_t *a, const char *ref);
static const conn_meta_t *xl_conns(const atari800_t *a, int *n);
static void xl_rebuild_joins(atari800_t *a);
/* The devices on the SIO bus and the cables (peripherals.c, compiled at the end of this file). */
static const board_data_t *bench_load(atari800_t *a, const board_data_t *machine);
static void sio_jack_bind(atari800_t *a, const char *host_jack);
static void sio_jack_joins(atari800_t *a);
static void sio_port_pin_step(atari800_t *a);
static void sio_port_fast_step(atari800_t *a, uint8_t host[SIO_PINS + 1]);
static void xl_run_pin(atari800_t *a, int cycles);
static void xl_osc_update(atari800_t *a);
static bool xe_bank_access(uint16_t ad, uint8_t portb, bool antic);
static void xe_ext_load(atari800_t *a);
static void xe_ext_store(atari800_t *a);
static void xs_update(atari800_t *a);
static void xe_apply_emmu(atari800_t *a);
static bool xs_empty_ok(const atari800_t *a, int part);
static uint8_t xs_fast_access(atari800_t *a, uint16_t ad, bool write, uint8_t wdata, bool antic, bool refresh);
static uint8_t xl_dram_peek(const atari800_t *a, uint16_t addr);
static void xl_dram_poke(atari800_t *a, uint16_t addr, uint8_t val);
static bool xl_rf_ok(const atari800_t *a);
static float xl_audio_sample(atari800_t *a);
static void xl_audio_update(atari800_t *a);
static float xl_audio_mix(atari800_t *a, float xp, float xc);
static const conn_meta_t board_conns[] = {
    { "J109", "LEFT CARTRIDGE",
      "1=/S4 A=RD4 2=A3 B=GND 3=A2 C=A4 4=A1 D=A5 5=A0 E=A6 6=MD4 F=A7 7=MD5 H=A8 "
      "8=MD2 J=A9 9=MD1 K=A12 10=MD0 L=MD3 11=MD6 M=MD7 12=/S4 N=A11 13=+5V P=A10 "
      "14=RD5 R=R/W 15=/S5 S=PHI2" },
    { "J108", "RIGHT CARTRIDGE",
      "1=/CCTL A=RD4 2=A3 B=GND 3=A2 C=A4 4=A1 D=A5 5=A0 E=A6 6=MD4 F=A7 7=MD5 H=A8 "
      "8=MD2 J=A9 9=MD1 K=A12 10=MD0 L=MD3 11=MD6 M=MD7 12=/S4 N=A11 13=+5V P=A10 "
      "14=RD4 R=R/W 15=/CCTL S=PHI2" },
    { "J107", "PERSONALITY SLOT",
      "1=MD0 A=MD1 2=MD2 B=MD4 3=MD3 C=MD5 4=MD7 D=MD6 5=PHI2 E=A2 6=A7 F=A9 7=A1 H=/S7 "
      "8=A8 J=A6 9=A5 K=A4 10=A3 L=A11 11=A10 M=A12 12=A12 N=/RAM_S5 13=/GTIA_CS P=/RAM_S4 "
      "14=/EXSEL R=/S6 15=/GBA S=A0 16=/WRITIME T=GBA 17=PHI1 U=R/W 18=/PIA_CS V=RASTIME "
      "19=/POKEY_CS W=/D6XX 20=A15 X=/D5XX 21=+5V Y=+5V 22=GND Z=GND" },
    { "J104", "RAM SLOT 1 ($0000)",
      "1=D0 A=D1 2=D2 B=D4 3=D3 C=D5 4=D7 D=D6 5=A0 E=A2 6=A7 F=A9 7=A1 H=A13 8=A8 J=A4 "
      "9=A5 K=A11 10=A3 L=A12 11=A10 12=A6 13=R/W_LATE 14=PHI2 15=RASTIME 16=R/W_EARLY "
      "17=/REF T=/REF U=/S1 18=/S0 19=+5V W=+5V 20=-5V X=-5V 21=+12V Y=+12V 22=GND Z=GND" },
    { "J103", "RAM SLOT 2 ($4000)",
      "1=D0 A=D1 2=D2 B=D4 3=D3 C=D5 4=D7 D=D6 5=A0 E=A2 6=A7 F=A9 7=A1 H=A13 8=A8 J=A4 "
      "9=A5 K=A11 10=A3 L=A12 11=A10 12=A6 13=R/W_LATE 14=PHI2 15=RASTIME 16=R/W_EARLY "
      "17=/REF T=/REF U=/S3 18=/S2 19=+5V W=+5V 20=-5V X=-5V 21=+12V Y=+12V 22=GND Z=GND" },
    { "J102", "RAM SLOT 3 ($8000)",
      "1=D0 A=D1 2=D2 B=D4 3=D3 C=D5 4=D7 D=D6 5=A0 E=A2 6=A7 F=A9 7=A1 H=A13 8=A8 J=A4 "
      "9=A5 K=A11 10=A3 L=A12 11=A10 12=A6 13=R/W_LATE 14=PHI2 15=RASTIME 16=R/W_EARLY "
      "17=/REF T=/REF U=/RAM_S5 18=/RAM_S4 19=+5V W=+5V 20=-5V X=-5V 21=+12V Y=+12V 22=GND Z=GND" },
    { "J101", "CPU SLOT",
      "1=LUM0 A=/LP 2=LUM2 B=CSYNC 3=LUM1 C=OSC 4=COL D=/REF 5=D0 E=D1 6=D2 F=D4 7=D3 H=D5 "
      "8=D7 J=D6 9=TRIG0 K=TRIG1 10=TRIG2 L=TRIG3 11=SELECT M=LUM3 12=A0 N=A2 13=A7 P=A9 "
      "14=A1 R=OPTION 15=A8 S=SPKR 16=A5 T=A4 17=START U=A11 18=A12 V=A3 19=A6 W=A10 20=A13 "
      "X=/RESET_A 21=PHI2 Y=R/W 22=PHI1 Z=/RNMI 23=/NMI AA=/IRQ 24=A15 BB=SYNC 25=/RESET_M "
      "CC=A14 26=+5V DD=+5V 27=/GTIA_CS EE=+12V 28=GND FF=GND" },
    { "J110", "CONTROLLER PORT 1", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J111", "CONTROLLER PORT 2", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J112", "CONTROLLER PORT 3", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J113", "CONTROLLER PORT 4", "1=UP 2=DOWN 3=LEFT 4=RIGHT 5=POT_B 6=TRIGGER 7=+5V 8=GND 9=POT_A" },
    { "J106", "KEYBOARD RIBBON",
      "1=ROW_Z103.14 2=ROW_Z103.1 3=ROW_Z103.2 4=ROW_Z103.15 5=ROW_Z103.4 6=ROW_Z103.13 "
      "7=ROW_Z103.12 8=ROW_Z103.5 9=/KR2 10=COL_Z104.1 11=COL_Z104.2 12=COL_Z104.15 "
      "13=COL_Z104.4 14=COL_Z104.5 15=COL_Z104.14 16=COL_Z104.13 17=COL_Z104.12" },
    { "J114", "CONSOLE SWITCHES", "1=SYSTEM_RESET(/RNMI) 2=OPTION 3=SELECT 4=START 5=GND" },
    { "J105", "INTERNAL SPEAKER", "1=+5V 2=SPEAKER_OUT" },
    { "J115", "TO POWER BOARD",
      "1=-5V 2=AUDIO_OUT 3=COMP_CHROMA 4=MOTOR_CTL 5=COMP_LUM 6=COMP_VIDEO 7=CLOCK_OUT "
      "8=CLOCK_IN 9=DATA_IN 10=DATA_OUT 11=PROCEED 12=COMMAND 13=SIO_AUDIO_IN 14=INTERRUPT "
      "15=GND 16=GND 17=+5V_B 18=+5V_A 19=+5V_A 20=MOD_VIDEO 21=+12V 22=GND" },
    { "J201", "FROM MOTHERBOARD",
      "1=-5V 2=AUDIO_OUT 3=COMP_CHROMA 4=MOTOR_CTL 5=COMP_LUM 6=COMP_VIDEO 7=CLOCK_OUT "
      "8=CLOCK_IN 9=DATA_IN 10=DATA_OUT 11=PROCEED 12=COMMAND 13=SIO_AUDIO_IN 14=INTERRUPT "
      "15=GND 16=GND 17=+5V_B 18=+5V_A 19=+5V_A 20=MOD_VIDEO 21=+12V 22=GND" },
    { "J202", "CONSOLE SW HEADER", "1=SYSTEM_RESET(/RNMI) 2=OPTION 3=SELECT 4=START" },
    { "J203", "RF TV OUTPUT", "1=RF_SIGNAL 2=GND" },
    { "J204", "SIO PERIPHERAL",
      "1=CLOCK_IN 2=CLOCK_OUT 3=DATA_IN 4=GND 5=DATA_OUT 6=GND 7=COMMAND 8=MOTOR "
      "9=PROCEED 10=+5V 11=AUDIO_IN 12=+12V 13=INTERRUPT" },
    { "J205", "MONITOR DIN-5",
      "1=COMP_LUM 2=GND 3=AUDIO_OUT 4=COMP_VIDEO 5=COMP_CHROMA" },
    { "J206", "9V AC POWER IN", "1=9VAC_HOT 2=GND" },
    { "J301", "CPU CARD EDGE -> J101", "" },
    { "J401", "OS ROM EDGE -> J107", "" },
    { "S1_J501", "RAM 1 EDGE -> J104", "" },
    { "S2_J501", "RAM 2 EDGE -> J103", "" },
    { "S3_J501", "RAM 3 EDGE -> J102", "" },
    { "J_LCART", "CART EDGE -> J109", "" },
};
#define N_BOARD_CONNS ((int)(sizeof(board_conns) / sizeof(board_conns[0])))

static const conn_meta_t *conn_table(const atari800_t *a, int *n) {
    if (a->xl) return xl_conns(a, n);
    *n = N_BOARD_CONNS;
    return board_conns;
}

/* ------------------------------------------------------------------------ */
/* LSI Pin-Level Electrical Socket Callbacks                                 */
/* ------------------------------------------------------------------------ */

/* 1. 6502B CPU (A303):
 * Unlike the C64 6510 (or later Atari Sally 6502C), the original Atari 800 CPU
 * card (CA017173) uses a standard NMOS 6502B with no internal tri-state /HALT:
 *   - Z302 FF1 (74LS74) latches ANTIC /HALT on the rising edge of FPHI0 onto
 *     /Q1 (CPU_BE_N: 0 when CPU owns bus, 1 when ANTIC steals the cycle);
 *   - Z301C (74LS02 NOR) gates off 6502 PHI0 (holding pin 37 low for the whole
 *     cycle) whenever CPU_BE_N is high, halting 6502B cleanly on both read and
 *     write cycles (producing the 1.14 MHz average PHI0 in FSM Table 7-1);
 *   - Z303 & Z304 (74LS244) tri-state 6502 A0..A15 when CPU_BE_N is high;
 *   - Z301B & Z301A force backplane R/W_EARLY high (Read) when CPU_BE_N is high. */
/* A 6502 changes its address, R/W and SYNC outputs after PHI2 has fallen, never while it is
 * high. The core has already advanced to the next cycle when the clock's falling edge is still
 * on its way through the board, so until PHI0 is seen low the pins keep showing the cycle that
 * is ending: decoders downstream never see a new address inside the old cycle's PHI2. */
static uint64_t cpu_bus_hold(atari800_t *a, uint64_t pins, bool phi0_high, bool *run) {
    const uint64_t bus = 0xFFFFull | M6502_RW;
    if (!phi0_high || (!((pins ^ a->cpu_bus_pins) & bus) && *run == a->cpu_bus_run)) {
        a->cpu_bus_pins = pins;
        a->cpu_bus_run = *run;
        return pins;
    }
    *run = a->cpu_bus_run;
    return a->cpu_bus_pins;
}

static void cpu6502_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    bool run = true;
    uint64_t pins = cpu_bus_hold(a, a->cpu_pins, pin_in(s, p, 37) != 0, &run);
    uint16_t addr = M6502_GET_ADDR(pins);
    bool write = (pins & M6502_RW) == 0;

    /* 6502B always drives its own local address pins (isolated from backplane by Z303/Z304)
     * and its local R/W pin 34 (isolated from backplane R/W_EARLY by Z301B/Z301A). */
    ic_drive_bus_cached(s, p, cpu6502_addr_pins, 16, addr, true, &a->cache_cpu_addr);
    pin_out(s, p, 34, DRV_BIT(!write));
    pin_out(s, p, 7, DRV_BIT((pins & M6502_SYNC) != 0));

    /* A real 6502B drives D0..D7 ONLY while its own PHI0 input (pin 37) is HIGH
     * AND it is performing a write cycle. Because Z301C holds 6502 pin 37 LOW
     * during ANTIC DMA cycles, 6502 automatically keeps D0..D7 in Hi-Z during DMA. */
    bool phi0_high = pin_in(s, p, 37) != 0;
    ic_drive_bus_cached(s, p, cpu6502_data_pins, 8, M6502_GET_DATA(pins),
                        phi0_high && write, &a->cache_cpu_data);
}

static const ic_type_t IC_6502B = {
    "6502B",
    "VSS:P RDY:m PHI1O:O /IRQ:m NC:O /NMI:m SYNC:O VCC:P "
    "A0:O A1:O A2:O A3:O A4:O A5:O A6:O A7:O A8:O A9:O A10:O A11:O VSS:P A12:O A13:O A14:O A15:O "
    "D7:B D6:B D5:B D4:B D3:B D2:B D1:B D0:B R/W:O NC:O NC:O PHI0:M SO:m PHI2O:O /RES:m",
    cpu6502_eval, 0, 0, 0, TECH_NMOS
};

/* 2. ANTIC (A302):
 * Drives FPHI0 (35, Wait: on schematic Fig 2-12, GTIA pin 29 makes F08 -> ANTIC pin 35 F00 & Z302 CLK.
 * So FPHI0 is an INPUT to ANTIC pin 35, and ANTIC divides it by 2 to output PHI0 on pin 34.).
 * Also drives /HALT (9), /REF (8), RDY (15, open-drain), /NMI (7, open-drain),
 * AN0..AN2 (2, 3, 5), A0..A15 (during stolen DMA cycles when Z303/Z304 are disabled),
 * and D0..D7 (during CPU reads of $D400-$D4FF.). */
static void antic_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    antic_t *an = &a->antic;

    /* Address bus A0..A15: driven by ANTIC during PHI1/PHI2 of a stolen cycle (halt_active). */
    ic_drive_bus_cached(s, p, antic_addr_pins, 16, an->dma_addr, an->halt_active, &a->cache_antic_addr);

    /* /REF (pin 8), RDY (pin 15, open-drain), /NMI (pin 7, open-drain) */
    pin_out(s, p, 8,  DRV_BIT(!an->ref_active));
    pin_out(s, p, 15, an->wsync_halt ? DRV_LO : DRV_Z);
    pin_out(s, p, 7,  an->nmi_pulse  ? DRV_LO : DRV_Z);

    /* Register read data on D0..D7 */
    ic_drive_bus_cached(s, p, antic_data_pins, 8, an->out_data, an->out_en, &a->cache_antic_data);
}

static const ic_type_t IC_ANTIC = {
    "ANTIC",
    "VSS:P AN0:O AN1:O /LP:m AN2:O /RNMI:m /NMI:O /REF:O /HALT:O "
    "A3:B A2:B A1:B A0:B R/W:m RDY:O A10:B A12:B A13:B A14:B A15:B "
    "VCC:P A11:B A9:B A8:B A7:B A6:B A5:B A4:B PHI2:m "
    "D0:B D1:B D2:B D3:B PHI0:O FPHI0:m /RES:m D7:B D6:B D5:B D4:B",
    antic_eval, 0, 0, 0, TECH_NMOS
};

/* 3. GTIA (A301):
 * Buffers OSC (pin 28) -> FPHI0 (pin 29).
 * Drives open-drain LUM0..3 (pins 22, 23, 24, 31), CSYNC (pin 25), COL (pin 21),
 * open-drain CONSOL pulldowns on S0..S3 (pins 12..15), and D0..D7 when /CS (pin 32)=0 & R/W=1 & PHI2=1. */
/* Whether GTIA's color delay input (pin 17) lets the chroma carrier out. On the 800 it is
 * DEL, which needs the +12 V bias; on the 800XL it is CADJ, the wiper of the R38
 * color-adjust pot (R37/R38 from +5A). */
static bool gtia_delay_ok(const atari800_t *a, const net_sim_t *s) {
    const sim_part_t *g = &s->parts[a->p_gtia];
    int p17 = part_pin(g, 17);
    if (p17 < 0 || s->pins[p17].fault == PF_OPEN) return false;
    if (a->xl)
        return a->p_xl_r38 >= 0 && !s->parts[a->p_xl_r38].removed && s->parts[a->p_xl_r38].rfault != RF_OPEN;
    return s->pins[p17].root >= 0 && s->nets[s->pins[p17].root].strength >= S_STRONG &&
           net_sim_read((net_sim_t *)s, p17) == 1;
}

static void gtia_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    gtia_t *g = &a->gtia;

    /* FPHI0 (pin 29) follows OSC (pin 28). If crystal X101 or J101.C or pin 28 is broken, FPHI0 stops. */
    int osc = pin_in(s, p, 28);
    pin_out(s, p, 29, DRV_BIT(osc));

    /* Open-drain video outputs LUM0..3 (pulled up by R302..R305 1K on CPU card) and CSYNC (R306 1K).
     * Note: GTIA pin 17 (DEL) requires +12V bias for the internal chroma phase delay line.
     * If +12V is missing or pin 17 is lifted, COL (pin 21) loses chroma carrier -> B&W display. */
    if ((int)g->cur_lum != a->cache_gtia_lum) {
        a->cache_gtia_lum = (int)g->cur_lum;
        pin_out(s, p, 22, (g->cur_lum & 1) ? DRV_Z : DRV_LO);
        pin_out(s, p, 23, (g->cur_lum & 2) ? DRV_Z : DRV_LO);
        pin_out(s, p, 24, (g->cur_lum & 4) ? DRV_Z : DRV_LO);
        pin_out(s, p, 31, (g->cur_lum & 8) ? DRV_Z : DRV_LO);
    }
    if ((int)g->cur_csync != a->cache_gtia_csync) {
        a->cache_gtia_csync = (int)g->cur_csync;
        /* CSYNC is driven both ways: on the 800XL it feeds a bare CD4050 input (U20 pin 14)
         * with no pull-up. */
        pin_out(s, p, 25, g->cur_csync ? DRV_LO : DRV_HI);
    }
    int col_drv = 0;
    if (g->cur_hue && osc && gtia_delay_ok(a, s))
        col_drv = 1;
    if (col_drv != a->cache_gtia_col) {
        a->cache_gtia_col = col_drv;
        pin_out(s, p, 21, DRV_BIT(col_drv));
    }

    /* Internal pull-ups on the trigger inputs T0-T2 (pins 8-10): on the 800XL, T2 is not
     * connected and reads 1. T3 (pin 11) is left to the board (RD5 on the XL, R13 to ground). */
    if (!a->gtia_trig_pu) {
        a->gtia_trig_pu = true;
        for (int i = 0; i < 3; i++) pin_out(s, p, 8 + i, DRV_PULLUP);
    }

    /* Open-drain CONSOL output latches on S0..S3 (pins 12..15) */
    if ((int)g->consol_out != a->cache_gtia_consol) {
        a->cache_gtia_consol = (int)g->consol_out;
        for (int i = 0; i < 4; i++)
            /* Internal pull-ups: the 800XL has none outside the chip on S0-S3. */
            pin_out(s, p, 12 + i, ((g->consol_out >> i) & 1) ? DRV_PULLUP : DRV_LO);
    }

    /* Register read on D0..D7 while /CS (pin 32) low, R/W (pin 33) high, PHI2 (pin 30) high. */
    bool rd = !pin_in(s, p, 32) && pin_in(s, p, 33) && pin_in(s, p, 30);
    if (rd) {
        uint8_t addr = (uint8_t)ic_read_bus(s, p, gtia_addr_pins, 5);
        uint8_t trig = (uint8_t)(pin_in(s, p, 8) | (pin_in(s, p, 9) << 1) |
                                 (pin_in(s, p, 10) << 2) | (pin_in(s, p, 11) << 3));
        uint8_t cons = (uint8_t)(pin_in(s, p, 12) | (pin_in(s, p, 13) << 1) |
                                 (pin_in(s, p, 14) << 2) | (pin_in(s, p, 15) << 3));
        uint8_t val = gtia_read(g, addr, trig, cons);
        ic_drive_bus_cached(s, p, gtia_data_pins, 8, val, true, &a->cache_gtia_data);
    } else if (a->cache_gtia_data != -1) {
        ic_drive_bus_cached(s, p, gtia_data_pins, 8, 0, false, &a->cache_gtia_data);
    }
}

static const ic_type_t IC_GTIA = {
    "GTIA",
    "A1:m A0:m VSS:P D3:B D2:B D1:B D0:B T0:m T1:m T2:m T3:m S0:m S1:m S2:m S3:m "
    "PAL:m DEL:O AN0:m AN1:m AN2:m COL:O LUM0:O LUM1:O LUM2:O CSYNC:O /HALT:m VCC:P "
    "OSC:M FPHI0:O PHI2:M LUM3:O /CS:M R/W:M D7:B D6:B D5:B D4:B A4:m A3:m A2:m",
    gtia_eval, 0, 0, 0, TECH_NMOS
};

/* 4. POKEY (A101):
 * Drives /K0../K5 (pins 23..18), open-drain /IRQ (pin 29), SOD (pin 28), AUDIO (pin 37),
 * and MD0..MD7 when /CS0 (pin 30)=0, CS1 (pin 31)=1, R/W (pin 32)=1, PHI2 (pin 7)=1. */
static void pokey_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    pokey_t *pk = &a->pokey;

    /* Inverted 6-bit keyboard scan outputs /K0../K5 */
    uint8_t inv_k = (~pk->kscan) & 0x3F;
    for (int i = 0; i < 6; i++)
        pin_out(s, p, pokey_k_pins[i], DRV_BIT((inv_k >> i) & 1));

    /* Open-drain /IRQ (pin 29), Serial Out Data (pin 28), Audio pulse (pin 37) */
    pin_out(s, p, 29, pokey_irq_asserted(pk) ? DRV_LO : DRV_Z);
    pin_out(s, p, 28, DRV_BIT(pk->sod_level));
    uint8_t aud_mix = (pk->out_ff[0] & ((pk->audc[0] & 0x0F) != 0)) ^
                      (pk->out_ff[1] & ((pk->audc[1] & 0x0F) != 0)) ^
                      (pk->out_ff[2] & ((pk->audc[2] & 0x0F) != 0)) ^
                      (pk->out_ff[3] & ((pk->audc[3] & 0x0F) != 0));
    pin_out(s, p, 37, DRV_BIT(aud_mix));

    /*Bus read on MD0..MD7 (fast-path when /CS0 pin 30 is HIGH.) */
    bool rd = !pin_in(s, p, 30) && pin_in(s, p, 31) && pin_in(s, p, 32) && pin_in(s, p, 7);
    if (rd) {
        uint8_t addr = (uint8_t)ic_read_bus(s, p, pokey_addr_pins, 4);
        ic_drive_bus_cached(s, p, pokey_data_pins, 8, pokey_read(pk, addr), true, &a->cache_pokey_data);
    } else {
        ic_drive_bus_cached(s, p, pokey_data_pins, 8, 0, false, &a->cache_pokey_data);
    }
}

static const ic_type_t IC_POKEY = {
    "POKEY",
    "VSS:P D3:B D4:B D5:B D6:B D7:B PHI2:M P6:m P7:m P4:m P5:m P2:m P3:m P0:m P1:m "
    "/KR2:m VCC:P /K5:O /K4:O /K3:O /K2:O /K1:O /K0:O SID:m /KR1:m BCLK:B OCLK:O "
    "SOD:O /IRQ:O /CS0:M CS1:M R/W:M A3:m A2:m A1:m A0:m AUD:O D0:B D1:B D2:B",
    pokey_eval, 0, 0, 0, TECH_NMOS
};

/* 5. 6520 PIA (A102):
 * Drives PA0..7, PB0..7 according to DDRA/DDRB (NMOS strong low, weak pull-up high on Port A,
 * push-pull on Port B), CA2 (39), CB2 (19), open-drain /IRQA (38) & /IRQB (37), and MD0..MD7.
 * Note: reading PIA PORTA/PORTB clears IRQ flags, so the side-effect read is latched once
 * per PHI2 cycle and served cleanly by pia_eval(). */
static void pia_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    pia6520_t *pia = &a->pia;

    for (int i = 0; i < 8; i++) {
        /* Port A has a pull-up inside the chip on every pin: an output only ever pulls low, and
         * an input with nothing on it reads high (the XL and XE boards have no resistors of
         * their own on the joystick lines and rely on it). */
        if (((pia->ddra >> i) & 1) && !((pia->ora >> i) & 1))
            pin_out(s, p, pia_pa_pins[i], DRV_LO);
        else
            pin_out(s, p, pia_pa_pins[i], DRV_PULLUP);

        if ((pia->ddrb >> i) & 1)
            pin_out(s, p, pia_pb_pins[i], DRV_BIT((pia->orb >> i) & 1));
        else
            pin_out(s, p, pia_pb_pins[i], DRV_Z);
    }

    int ca2 = pia6520_ca2_out(pia);
    int cb2 = pia6520_cb2_out(pia);
    /* CA2 has a pull-up inside the chip like port A: as an input it reads high */
    pin_out(s, p, 39, ca2 < 0 ? DRV_PULLUP : DRV_BIT(ca2));
    pin_out(s, p, 19, cb2 < 0 ? DRV_Z : DRV_BIT(cb2));
    pin_out(s, p, 38, pia6520_irqa(pia) ? DRV_LO : DRV_Z);
    pin_out(s, p, 37, pia6520_irqb(pia) ? DRV_LO : DRV_Z);

    ic_drive_bus_cached(s, p, pia_data_pins, 8, pia->out_data, pia->out_en, &a->cache_pia_data);
}

/* The PIA's control line and IRQ outputs, packed, to see whether a CA1/CB1/CA2/CB2 edge moved them. */
static int pia_ctl_pins(const pia6520_t *pia) {
    return (pia6520_ca2_out(pia) + 1) | ((pia6520_cb2_out(pia) + 1) << 2) |
           (pia6520_irqa(pia) << 4) | (pia6520_irqb(pia) << 5);
}

static const ic_type_t IC_PIA6520 = {
    "6520 PIA",
    "VSS:P PA0:B PA1:B PA2:B PA3:B PA4:B PA5:B PA6:B PA7:B "
    "PB0:B PB1:B PB2:B PB3:B PB4:B PB5:B PB6:B PB7:B CB1:m CB2:B VCC:P "
    "R/W:m CS0:m /CS2:m CS1:m ENABLE:m D7:B D6:B D5:B D4:B D3:B D2:B D1:B D0:B "
    "/RES:m RS1:m RS0:m /IRQB:O /IRQA:O CA2:B CA1:m",
    pia_eval, 0, 0, 0, TECH_NMOS
};



/* ------------------------------------------------------------------------ */
/* Cartridge Edge-Slot Evaluation (Left J109 & Right J108)                   */
/* ------------------------------------------------------------------------ */

/* What the computer puts on one slot pin: everything on that net but the slot's own drive. */
static drive_t slot_wire(net_sim_t *s, int pin) {
    const sim_pin_t *p = &s->pins[pin];
    if (p->root < 0 || p->fault == PF_OPEN) return DRV_Z;
    const sim_net_t *n = &s->nets[p->root];
    if (n->rail == RAIL_VCC) return DRIVE(S_SUPPLY, 1);
    if (n->rail == RAIL_GND) return DRIVE(S_SUPPLY, 0);
    drive_t d = net_sim_drive_except(s, pin, pin);
    if (DRV_STRENGTH(d) == S_Z && (p->flags & PIN_POWER) && n->strength >= S_STRONG)
        d = DRIVE(n->strength, n->level);
    return d;
}

static bool slot_high(drive_t d) { return DRV_STRENGTH(d) > S_Z && DRV_LEVEL(d); }

/* A board connector that is a port: each pin's wire goes out of the port, and whatever the far
 * end drives comes back onto the same pin. pin[n] is the board pin for the port's pin n, or -1.
 * Supply pins, and those whose bit is set in `wires_only`, only go out: the far end takes them
 * as it finds them and cannot move them. `also`, when given, is what something else plugged onto
 * the same pins drives on each. */
static void conn_wires(net_sim_t *s, port_t *pt, const int *pin, const drive_t *also) {
    for (int n = 1; n <= pt->npins; n++) {
        pt->out[n] = pin[n] >= 0 ? slot_wire(s, pin[n]) : DRV_Z;
        if (also) pt->out[n] = drive_join(pt->out[n], also[n]);
    }
}

static void conn_exchange(net_sim_t *s, port_t *pt, const int *pin, uint32_t wires_only, const drive_t *also) {
    conn_wires(s, pt, pin, also);
    port_exchange(pt);
    for (int n = 1; n <= pt->npins; n++)
        if (pin[n] >= 0 && !(s->pins[pin[n]].flags & PIN_POWER) && !((wires_only >> n) & 1))
            net_sim_drive(s, pin[n], also ? drive_join(pt->in[n], also[n]) : pt->in[n]);
}

/* The slot connector is such a port. The link is tight, so a read completes within the cycle. */
static void slot_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    int k = (int)(p - s->parts) == a->slot[0].part ? 0 : 1;
    struct cart_slot *sl = &a->slot[k];
    port_t *pt = &a->ports[k];
    if (!pt->link) {
        if (sl->driving)
            for (int n = 1; n <= CART_PINS; n++) net_sim_drive(s, sl->pin[n], DRV_Z);
        sl->driving = false;
        return;
    }
    conn_exchange(s, pt, sl->pin, 0, NULL);
    sl->driving = true;
    /* what the fast path will need to know when it takes over */
    sl->rd[0] = sl->fin_rd4 && slot_high(pt->in[sl->fin_rd4]);
    sl->rd[1] = sl->fin_rd5 && slot_high(pt->in[sl->fin_rd5]);
    a->f_rd4 = a->slot[0].rd[0] || a->slot[1].rd[0];
    a->f_rd5 = a->slot[0].rd[1] || a->slot[1].rd[1];
    drive_t cctl = pt->out[CARTP_CCTL];
    if (DRV_STRENGTH(cctl) > S_Z && !DRV_LEVEL(cctl)) a->f_valid = 0;      /* the banks may be moving */
}

/* What the computer takes in from outside: only what its ports' links bring. */
static const char *computer_audit(block_t *b) {
    atari800_t *a = b->self;
    static char why[96];
    for (int i = 0; i < a->nctrl; i++)
        if (a->joy[i] && !a->ctrl_port[i]->link) {
            snprintf(why, sizeof why, "CTRL %d reads a stick with nothing plugged in", i + 1);
            return why;
        }
    return NULL;
}

static block_t *make_800(void)   { atari800_t *a = atari800_create(true);    return a ? &a->blk : NULL; }
static block_t *make_800xl(void) { atari800_t *a = atari800_create_xl(true); return a ? &a->blk : NULL; }
static block_t *make_130xe(void) { atari800_t *a = atari800_create_xe(true); return a ? &a->blk : NULL; }
static void computer_destroy(block_t *b) { atari800_destroy(b->self); }
/* A plug went into one of the XL's or 130XE's sockets, or came out. */
static void computer_plugged(block_t *b, port_t *p) {
    atari800_t *a = b->self;
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].port == p) { atari800_rebuild(a); return; }
    for (int k = 0; k < a->nxt; k++)
        if (a->xt[k].port == p) { atari800_rebuild(a); return; }
}

/* The computer's own parameters: "standard" is which video parts are fitted, "NTSC" or "PAL". */
static const char *computer_set(block_t *b, const char *key, const char *value) {
    atari800_t *a = b->self;
    if (!strcmp(key, "socket_cycles") && a->nxs) {
        /* the fast path's cycles on the XL's and 130XE's sockets: "learned" or "all" (xe_sockets.c) */
        if (!strcmp(value, "learned")) a->xs_learn = true;
        else if (!strcmp(value, "all")) a->xs_learn = false;
        else return "socket_cycles is learned or all";
        a->xc_valid = false;
        return NULL;
    }
    if (!strcmp(key, "pb6_wire") && a->xe) {
        /* a wire added to the board: PIA pin 16 (PB6) to U34 pin 12 */
        if (!strcmp(value, "on")) a->pb6_wire = true;
        else if (!strcmp(value, "off")) a->pb6_wire = false;
        else return "pb6_wire is on or off";
        if (a->nxs > 1) net_sim_mark_dirty(&a->sim, a->xs[1].part);
        return NULL;
    }
    if (!strcmp(key, "emmu") && a->xe) {
        /* U34/U35: "pal" = PAL16L8 with U35 (74LS95), "custom" = Atari's C025953 and no U35 */
        if (!strcmp(value, "custom")) a->xe_custom_emmu = true;
        else if (!strcmp(value, "pal")) a->xe_custom_emmu = false;
        else return "emmu is custom (C025953, no U35) or pal (PAL16L8 with U35)";
        xe_apply_emmu(a);
        atari800_rebuild(a);
        return NULL;
    }
    if (strcmp(key, "standard")) return "no such setting: there is standard";
    if (!strcmp(value, "PAL")) atari800_set_pal_fitted(a, true);
    else if (!strcmp(value, "NTSC")) atari800_set_pal_fitted(a, false);
    else return "the standard is NTSC or PAL";
    return NULL;
}

static void computer_params(block_t *b, void (*put)(void *ctx, const char *key, const char *value), void *ctx) {
    put(ctx, "standard", atari800_pal_fitted(b->self) ? "PAL" : "NTSC");
    if (((atari800_t *)b->self)->xe) put(ctx, "emmu", ((atari800_t *)b->self)->xe_custom_emmu ? "custom" : "pal");
}

/* ---- save states ----
 *
 * The computer's own record: its board's solver, its chips (all of them parts of this block, not
 * blocks of their own: the 6502, ANTIC, GTIA, POKEY, PIA, the ROM copies in their sockets), its
 * memory, its jacks' and slots' state, its video tap and picture, its audio and its instruments.
 * The ROM parts read buffers of this block, so their image pointers are this run's. */
static void mark_rom_parts(atari800_t *a) {
    int rom[] = { a->p_rom_f, a->p_rom_e, a->p_rom_math, a->p_lc_rom[0], a->p_lc_rom[1], a->p_lc_rom[2],
                  a->p_lc_rom[3], a->xl ? a->p_xl_rom[0] : -1, a->xl ? a->p_xl_rom[1] : -1 };
    for (size_t i = 0; i < sizeof rom / sizeof rom[0]; i++)
        if (rom[i] >= 0 && rom[i] < a->sim.nparts && a->sim.parts[rom[i]].state) a->sim.parts[rom[i]].state_keep = sizeof(const uint8_t *);
}

/* A buffer this block may or may not have: a flag, then its bytes. */
static void put_opt(state_out_t *o, const void *p, size_t n) {
    state_u8(o, p != NULL);
    if (p) state_blob(o, p, n);
}

static bool get_opt(state_in_t *in, uint8_t **p, size_t n) {
    bool have = state_get_u8(in);
    if (!state_ok(in)) return false;
    if (!have) { free(*p); *p = NULL; return true; }
    if (!*p && !(*p = calloc(n, 1))) return state_fail(in, "out of memory");
    return state_get_blob(in, *p, n);
}

static const state_keep_t save_keep[] = {
    STATE_KEEP(atari800_t, screen), STATE_KEEP(atari800_t, vtap), STATE_KEEP(atari800_t, fram),
    STATE_KEEP(atari800_t, cpu.user_data), STATE_KEEP(atari800_t, cpu.in_cb), STATE_KEEP(atari800_t, cpu.out_cb),
    STATE_KEEP(atari800_t, xex_buf), STATE_KEEP(atari800_t, bench_bd), STATE_KEEP(atari800_t, bench_part),
    STATE_KEEP(atari800_t, vb.chip), STATE_KEEP(atari800_t, vb.mem), STATE_KEEP(atari800_t, vb.frame),
    STATE_KEEP(atari800_t, vb.seen), STATE_KEEP(atari800_t, blk), STATE_KEEP(atari800_t, ports),
    STATE_KEEP(atari800_t, video_port), STATE_KEEP(atari800_t, video_jack), STATE_KEEP(atari800_t, sio_port),
    STATE_KEEP(atari800_t, ctrl_port), STATE_KEEP(atari800_t, la.bus), STATE_KEEP(atari800_t, la.lev),
    STATE_KEEP(atari800_t, la.unk), STATE_KEEP(atari800_t, st_hi), STATE_KEEP(atari800_t, st_lo),
    STATE_KEEP(atari800_t, st_float), STATE_KEEP(atari800_t, st_fight), STATE_KEEP(atari800_t, pst_hi),
    STATE_KEEP(atari800_t, pst_lo), STATE_KEEP(atari800_t, pst_off), STATE_KEEP(atari800_t, pst_weak),
    STATE_KEEP(atari800_t, pin_func), STATE_KEEP(atari800_t, conn_strings), STATE_KEEP(atari800_t, xe_ext),
    /* the 130XE's sockets: what they hold is the graph's, and their tables point at its ports */
    STATE_KEEP_FROM_TO(atari800_t, xs, xc) };
#define SAVE_NKEEP ((int)(sizeof save_keep / sizeof save_keep[0]))

static void computer_save(block_t *b, state_out_t *o) {
    atari800_t *a = b->self;
    if (a->vb.fitted) { state_out_fail(o, "its VBXE board cannot be saved yet"); return; }
    mark_rom_parts(a);
    state_u8(o, (uint8_t)(a->pal | (a->xe_custom_emmu << 1)));   /* the parts fitted: bit 0 PAL, bit 1 custom EMMU */
    net_sim_save(&a->sim, o);
    state_put_struct(o, "Atari computer", a, offsetof(atari800_t, screen), sizeof *a, save_keep, SAVE_NKEEP);
    state_blob(o, a->screen, (size_t)GTIA_SCREEN_W * GTIA_SCREEN_H * sizeof *a->screen);
    state_blob(o, a->vtap, (size_t)VTAP_SIZE * sizeof *a->vtap);
    put_opt(o, a->fram, 0x10000);
    put_opt(o, a->xe_ext, 0x10000);
    put_opt(o, a->xex_buf, a->xex_len);
    put_opt(o, a->la.bus, (size_t)LA_DEPTH * sizeof *a->la.bus);
    put_opt(o, a->la.lev, (size_t)LA_DEPTH * sizeof *a->la.lev);
    put_opt(o, a->la.unk, (size_t)LA_DEPTH * sizeof *a->la.unk);
    uint32_t *st[] = { a->st_hi, a->st_lo, a->st_float, a->st_fight }, *pst[] = { a->pst_hi, a->pst_lo, a->pst_off, a->pst_weak };
    for (int i = 0; i < 4; i++) put_opt(o, st[i], (size_t)a->sim.nnets * sizeof(uint32_t));
    for (int i = 0; i < 4; i++) put_opt(o, pst[i], (size_t)a->sim.npins * sizeof(uint32_t));
}

static const char *computer_load(block_t *b, state_in_t *in) {
    atari800_t *a = b->self;
    if (a->vb.fitted) return "its VBXE board cannot be loaded yet";
    uint8_t fitted = state_get_u8(in);
    if (!state_ok(in)) return NULL;
    bool pal = fitted & 1, custom = (fitted >> 1) & 1;
    if (pal != a->pal) atari800_set_pal_fitted(a, pal);      /* the parts it was saved with */
    if (a->xe && custom != a->xe_custom_emmu) {
        a->xe_custom_emmu = custom;
        xe_apply_emmu(a);
        atari800_rebuild(a);
    }
    mark_rom_parts(a);
    if (!net_sim_load(&a->sim, in)) return NULL;
    bool xl = a->xl, xe = a->xe;
    if (!state_get_struct(in, "Atari computer", a, offsetof(atari800_t, screen), sizeof *a, save_keep, SAVE_NKEEP)) return NULL;
    if (a->xl != xl || a->xe != xe) return "it is another Atari computer in the state file";
    state_get_blob(in, a->screen, (size_t)GTIA_SCREEN_W * GTIA_SCREEN_H * sizeof *a->screen);
    state_get_blob(in, a->vtap, (size_t)VTAP_SIZE * sizeof *a->vtap);
    get_opt(in, &a->fram, 0x10000);
    get_opt(in, &a->xe_ext, 0x10000);
    get_opt(in, &a->xex_buf, a->xex_len);
    get_opt(in, (uint8_t **)&a->la.bus, (size_t)LA_DEPTH * sizeof *a->la.bus);
    get_opt(in, (uint8_t **)&a->la.lev, (size_t)LA_DEPTH * sizeof *a->la.lev);
    get_opt(in, (uint8_t **)&a->la.unk, (size_t)LA_DEPTH * sizeof *a->la.unk);
    uint32_t **st[] = { &a->st_hi, &a->st_lo, &a->st_float, &a->st_fight }, **pst[] = { &a->pst_hi, &a->pst_lo, &a->pst_off, &a->pst_weak };
    for (int i = 0; i < 4; i++) get_opt(in, (uint8_t **)st[i], (size_t)a->sim.nnets * sizeof(uint32_t));
    for (int i = 0; i < 4; i++) get_opt(in, (uint8_t **)pst[i], (size_t)a->sim.npins * sizeof(uint32_t));
    return NULL;
}

const block_class_t ATARI_800_BLOCK = { .type = "atari800", .title = "Atari 800", .create = make_800,
    .destroy = computer_destroy, .audit = computer_audit, .set = computer_set, .params = computer_params,
    .state_version = 1, .save = computer_save, .load = computer_load, };
const block_class_t ATARI_800XL_BLOCK = { .type = "atari800xl", .title = "Atari 800XL", .create = make_800xl,
    .destroy = computer_destroy, .audit = computer_audit, .set = computer_set, .params = computer_params,
    .state_version = 1, .save = computer_save, .load = computer_load,
    .plugged = computer_plugged };
const block_class_t ATARI_130XE_BLOCK = { .type = "atari130xe", .title = "Atari 130XE", .create = make_130xe,
    .destroy = computer_destroy, .audit = computer_audit, .set = computer_set, .params = computer_params,
    .state_version = 1, .save = computer_save, .load = computer_load,
    .plugged = computer_plugged };
static const block_class_t *computer_class(const atari800_t *a) {
    return a->xe ? &ATARI_130XE_BLOCK : a->xl ? &ATARI_800XL_BLOCK : &ATARI_800_BLOCK;
}

/* Makes a board connector a cartridge port. `rewire` lists fingers whose line is on a pad of
 * another name on this board ("" for a finger the slot leaves unconnected), ending with 0. */
typedef struct { int finger; const char *pad; } slot_rewire_t;
static void slot_setup(atari800_t *a, int part, const char *name, const slot_rewire_t *rewire,
                       int fin_s4, int fin_s5, int fin_rd4, int fin_rd5) {
    if (part < 0 || a->nslots >= 2) return;
    net_sim_t *s = &a->sim;
    int k = a->nslots++;
    struct cart_slot *sl = &a->slot[k];
    sl->part = part;
    sl->fin_s4 = fin_s4; sl->fin_s5 = fin_s5; sl->fin_rd4 = fin_rd4; sl->fin_rd5 = fin_rd5;
    for (int n = 1; n <= CART_PINS; n++) {
        const char *pad = cart_finger_name(n);
        for (const slot_rewire_t *r = rewire; r && r->finger; r++)
            if (r->finger == n) pad = r->pad;
        int pi = -1;
        const char *dot = strchr(pad, '.');
        if (dot) {                      /* a line this connector lacks, taken from another part's pad */
            char ref[16];
            snprintf(ref, sizeof ref, "%.*s", (int)(dot - pad), pad);
            int other = net_sim_find_part(s, ref);
            if (other >= 0) pi = atari800_pad_pin(a, other, dot + 1);
            sl->pin[n] = pi;
            continue;                   /* its flags belong to the part that owns it */
        }
        if (pad[0]) pi = atari800_pad_pin(a, part, pad);
        sl->pin[n] = pi;
        if (pi < 0) continue;
        if (n == CARTP_VCC || n == CARTP_GND) {
            s->pins[pi].flags = PIN_POWER;
            s->pin_names[pi] = strdup(n == CARTP_GND ? "GND" : "VCC");
        } else {
            s->pins[pi].flags = PIN_SENSE | PIN_IN | PIN_OUT;
        }
    }
    a->blk.cls = computer_class(a);
    a->blk.self = a;
    snprintf(a->blk.name, sizeof a->blk.name, "%s", a->xe ? "130XE" : a->xl ? "800XL" : "800");
    port_init_wires(&a->ports[k], &a->blk, name, CART_FAMILY, CART_PINS);
    a->blk.ports = a->ports;
    a->blk.nports = a->nslots;
    s->parts[part].eval = slot_eval;
}

/* Makes the computer's SIO jack a port. Called once the slots are set up: it follows them. */
static void sio_port_setup(atari800_t *a, int jack_part) {
    if (jack_part < 0 || a->sio_port) return;
    a->blk.cls = computer_class(a);
    a->blk.self = a;
    snprintf(a->blk.name, sizeof a->blk.name, "%s", a->xe ? "130XE" : a->xl ? "800XL" : "800");
    port_t *pt = &a->ports[a->nslots];
    if (!port_init_wires(pt, &a->blk, "SIO", SIO_FAMILY, SIO_PINS)) return;
    pt->parts = &a->sio_parts;
    a->sio_port = pt;
    a->blk.ports = a->ports;
    a->blk.nports = a->nslots + 1;
}

static uint32_t jack_read(const video_jack_t *j, video_reader_t *rd, video_sink_fn sink, void *to, uint32_t max_backlog) {
    atari800_t *a = j->ctx;
    return vidlink_read(rd, a, j == &a->video_jack[0], sink, to, max_backlog);
}

static void ctrl_ports_setup(atari800_t *a);

/* Makes the computer's two video jacks ports. Called once the SIO ports are set up: they follow. */
static void video_ports_setup(atari800_t *a) {
    if (a->video_port[0]) return;
    a->blk.cls = computer_class(a);
    a->blk.self = a;
    if (!a->blk.name[0]) snprintf(a->blk.name, sizeof a->blk.name, "%s", a->xe ? "130XE" : a->xl ? "800XL" : "800");
    a->blk.ports = a->ports;
    static const char *const names[2] = { "RF", "MONITOR" }, *const fams[2] = { VIDEO_RF_FAMILY, VIDEO_COMPOSITE_FAMILY };
    for (int i = 0; i < 2; i++) {
        a->video_jack[i] = (video_jack_t){ .ctx = a, .read = jack_read };
        port_t *pt = &a->ports[a->blk.nports];
        port_init_source(pt, &a->blk, names[i], fams[i], &a->video_jack[i]);
        a->video_port[i] = pt;
        a->blk.nports++;
    }
    ctrl_ports_setup(a);
}

/* Makes the controller jacks ports. Called once the video jacks are set up: they follow. Each
 * jack holds its switch lines up and gives the plug +5 V and ground; a stick's closed switch
 * brings ground back on its line. */
static void ctrl_ports_setup(atari800_t *a) {
    if (a->nctrl) return;
    static const char *const names[4] = { "CTRL 1", "CTRL 2", "CTRL 3", "CTRL 4" };
    int n = a->xl ? 2 : 4;
    for (int i = 0; i < n; i++) {
        port_t *pt = &a->ports[a->blk.nports];
        if (!port_init_wires(pt, &a->blk, names[i], CTRL_FAMILY, CTRL_PINS)) return;
        pt->tight = true;               /* the plug goes straight into the jack */
        for (int k = 1; k <= CTRL_PINS; k++) pt->out[k] = DRV_PULLUP;
        pt->out[CTRL_POT_A] = pt->out[CTRL_POT_B] = DRV_Z;
        pt->out[CTRL_5V] = DRIVE(S_SUPPLY, 1);
        pt->out[CTRL_GND] = DRIVE(S_SUPPLY, 0);
        a->ctrl_port[i] = pt;
        a->nctrl++;
        a->blk.nports++;
    }
}

port_t *atari800_ctrl_port(atari800_t *a, int jack) {
    return jack >= 0 && jack < a->nctrl ? a->ctrl_port[jack] : NULL;
}

/* Reads the controller jacks' switch lines: a line pulled low past the jack's own pull-up is a
 * closed switch. What changed goes onto the board's nets. */
static void ctrl_poll(atari800_t *a) {
    static const int pin_of[5] = { CTRL_UP, CTRL_DOWN, CTRL_LEFT, CTRL_RIGHT, CTRL_TRIGGER };
    bool changed = false;
    for (int i = 0; i < a->nctrl; i++) {
        port_t *pt = a->ctrl_port[i];
        uint8_t bits = 0;
        if (pt->link) {
            port_exchange(pt);
            for (int k = 0; k < 5; k++) {
                drive_t d = pt->in[pin_of[k]];
                if (DRV_STRENGTH(d) > S_PULL && !DRV_LEVEL(d)) bits |= (uint8_t)(1u << k);
            }
        }
        if (a->joy[i] != bits) { a->joy[i] = bits; changed = true; }
    }
    if (changed) atari800_rebuild(a);
}

port_t *atari800_rf_port(atari800_t *a) { return a->video_port[0]; }
port_t *atari800_monitor_port(atari800_t *a) { return a->video_port[1]; }
port_t *atari800_sio_port(atari800_t *a) { return a->sio_port; }

port_t *atari800_cart_port(atari800_t *a, int slot) {
    return slot >= 0 && slot < a->nslots ? &a->ports[slot] : NULL;
}

/* The fast path's picture of the slots is read through the pins, as the bus would read them.
 * A slot at rest: supplied, nothing selected, the clock low. */
static void slot_idle(atari800_t *a, int k) {
    const struct cart_slot *sl = &a->slot[k];
    port_t *pt = &a->ports[k];
    for (int n = 1; n <= CART_PINS; n++) pt->out[n] = DRV_Z;
    pt->out[CARTP_VCC] = DRIVE(S_SUPPLY, 1);
    pt->out[CARTP_GND] = DRIVE(S_SUPPLY, 0);
    if (sl->fin_s4) pt->out[sl->fin_s4] = DRV_HI;
    if (sl->fin_s5) pt->out[sl->fin_s5] = DRV_HI;
    pt->out[CARTP_CCTL] = DRV_HI;
    pt->out[CARTP_RW] = DRV_HI;
    pt->out[CARTP_PHI2] = DRV_LO;
}

/* Reads each slot's RD4/RD5 and forgets what the windows held. */
static void slot_straps(atari800_t *a) {
    a->f_rd4 = a->f_rd5 = false;
    a->f_valid = 0;
    for (int k = 0; k < a->nslots; k++) {
        struct cart_slot *sl = &a->slot[k];
        port_t *pt = &a->ports[k];
        sl->rd[0] = sl->rd[1] = false;
        if (!pt->link) continue;
        port_exchange(pt);
        sl->rd[0] = sl->fin_rd4 && slot_high(pt->in[sl->fin_rd4]);
        sl->rd[1] = sl->fin_rd5 && slot_high(pt->in[sl->fin_rd5]);
        a->f_rd4 |= sl->rd[0];
        a->f_rd5 |= sl->rd[1];
    }
}

void atari800_slot_changed(atari800_t *a) {
    for (int k = 0; k < a->nslots; k++) {
        net_sim_mark_dirty(&a->sim, a->slot[k].part);
        if (a->ports[k].link) slot_idle(a, k);
    }
    slot_straps(a);
}

/* Reads one 256-byte page of $8000-$BFFF out of whichever slot holds that window. */
static void slot_learn_page(atari800_t *a, unsigned page) {
    int half = page >= 32;
    uint8_t *dst = &a->f_cart[page << 8];
    memset(dst, 0xFF, 256);
    for (int k = 0; k < a->nslots; k++) {
        const struct cart_slot *sl = &a->slot[k];
        port_t *pt = &a->ports[k];
        int sel = half ? sl->fin_s5 : sl->fin_s4;
        if (!pt->link || !sl->rd[half] || !sel) continue;
        /* Start from a slot at rest: the pins may still show the last cycle made at pin level,
         * and with the other half's select left low a 16K cartridge answers with that half. */
        slot_idle(a, k);
        pt->out[sel] = DRV_LO;
        for (unsigned i = 0; i < 256; i++) {
            unsigned ad = ((page & 31u) << 8) | i;
            for (int b = 0; b < 13; b++) pt->out[cart_addr_fingers[b]] = DRV_BIT((ad >> b) & 1);
            port_exchange(pt);
            uint8_t v = 0;
            for (int b = 0; b < 8; b++) {
                drive_t d = pt->in[cart_data_fingers[b]];
                if (DRV_STRENGTH(d) == S_Z || DRV_LEVEL(d)) v |= (uint8_t)(1u << b);
            }
            dst[i] = v;
        }
        slot_idle(a, k);
        port_exchange(pt);
    }
    a->f_valid |= 1ull << page;
}

static inline uint8_t fast_cart(const atari800_t *a, uint16_t ad) {
    unsigned o = ad & 0x3FFFu;
    if (!((a->f_valid >> (o >> 8)) & 1)) slot_learn_page((atari800_t *)a, o >> 8);
    return a->f_cart[o];
}

bool atari800_cart_peek(const atari800_t *a, uint16_t ad, uint8_t *v) {
    if (ad < 0x8000u || ad >= 0xC000u || !(ad >= 0xA000u ? a->f_rd5 : a->f_rd4)) return false;
    *v = fast_cart(a, ad);
    return true;
}

/* One access to the cartridge control page ($D5xx) on the fast path, made on the slots' pins:
 * a write of `wdata`, or a read when it is negative. Returns the byte a cartridge answered a
 * read with, or -1. The windows may show something else afterward. */
static int slot_cctl(atari800_t *a, uint16_t addr, int wdata) {
    int got = -1;
    bool any = false;
    for (int k = 0; k < a->nslots; k++) {
        const struct cart_slot *sl = &a->slot[k];
        port_t *pt = &a->ports[k];
        if (!pt->link || sl->pin[CARTP_CCTL] < 0) continue;
        any = true;
        slot_idle(a, k);            /* nothing else selected, whatever the pins last showed */
        for (int b = 0; b < 13; b++) pt->out[cart_addr_fingers[b]] = DRV_BIT((addr >> b) & 1);
        pt->out[CARTP_RW] = DRV_BIT(wdata < 0);
        for (int b = 0; b < 8; b++)
            pt->out[cart_data_fingers[b]] = wdata < 0 ? DRV_Z : DRV_BIT((wdata >> b) & 1);
        pt->out[CARTP_CCTL] = DRV_LO;
        pt->out[CARTP_PHI2] = DRV_HI;
        port_exchange(pt);
        if (wdata < 0) {
            int v = 0, driven = 0;
            for (int b = 0; b < 8; b++) {
                drive_t d = pt->in[cart_data_fingers[b]];
                if (DRV_STRENGTH(d) > S_Z) driven++;
                v |= DRV_LEVEL(d) << b;
            }
            if (driven == 8) got = v;
        }
        pt->out[CARTP_PHI2] = DRV_LO;
        port_exchange(pt);
        slot_idle(a, k);
    }
    if (any) slot_straps(a);
    return got;
}

/* ------------------------------------------------------------------------ */
/* Keyboard Matrix Table (Exact Field Service Manual Page 7-38 Coordinates.) */
/* ------------------------------------------------------------------------ */

/* Exact key matrix from Field Service Manual Page 7-38 ("Keyboard Connection Chart")
 * wired onto Z103 (C=/K3, B=/K4, A=/K5) and Z104 (C=/K0, B=/K1, A=/K2).
 *
 * How POKEY's 6-bit counter `kscan = (row << 3) | col` maps to Z103/Z104 pins:
 *   `/K5../K0 = ~kscan`.
 *   Z103 `sel = C*4 + B*2 + A = (/K3)*4 + (/K4)*2 + (/K5) = bitrev3(~row & 7)`.
 *   Z104 `sel = C*4 + B*2 + A = (/K0)*4 + (/K1)*2 + (/K2) = bitrev3(~col & 7)`.
 *   CD4051 channel `sel` connects to pin `{13, 14, 15, 12, 1, 5, 2, 4}[sel]`:
 *
 *   Row index `r` in `net_kbr[]`:
 *     kscan row 0 -> Z103 sel 7 (pin 4,  KBR_P4)  -> r = 4
 *     kscan row 1 -> Z103 sel 3 (pin 12, KBR_P12) -> r = 6
 *     kscan row 2 -> Z103 sel 5 (pin 5,  KBR_P5)  -> r = 7
 *     kscan row 3 -> Z103 sel 1 (pin 14, KBR_P14) -> r = 0
 *     kscan row 4 -> Z103 sel 6 (pin 2,  KBR_P2)  -> r = 2
 *     kscan row 5 -> Z103 sel 2 (pin 15, KBR_P15) -> r = 3
 *     kscan row 6 -> Z103 sel 4 (pin 1,  KBR_P1)  -> r = 1
 *     kscan row 7 -> Z103 sel 0 (pin 13, KBR_P13) -> r = 5
 *
 *   Col index `c` in `net_kbc[]` (`c = 8` means `/KR2`):
 *     kscan col 0 -> Z104 sel 7 (pin 4,  KBC_P4)  -> c = 3
 *     kscan col 1 -> Z104 sel 3 (pin 12, KBC_P12) -> c = 7
 *     kscan col 2 -> Z104 sel 5 (pin 5,  KBC_P5)  -> c = 4
 *     kscan col 3 -> Z104 sel 1 (pin 14, KBC_P14) -> c = 5
 *     kscan col 4 -> Z104 sel 6 (pin 2,  KBC_P2)  -> c = 1
 *     kscan col 5 -> Z104 sel 2 (pin 15, KBC_P15) -> c = 2
 *     kscan col 6 -> Z104 sel 4 (pin 1,  KBC_P1)  -> c = 0
 *     kscan col 7 -> Z104 sel 0 (pin 13, KBC_P13) -> c = 6 */
static const int8_t key_matrix[AKEY_COUNT][2] = {
    /* kscan row 0 (0x00..0x07 -> r=4): L(00), J(01), ;(02), K(05), +(06), *(07), CTRL(/KR2) */
    [AKEY_L]         = { 4, 3 }, [AKEY_J]         = { 4, 7 }, [AKEY_SEMICOLON] = { 4, 4 },
    [AKEY_K]         = { 4, 2 }, [AKEY_PLUS]      = { 4, 0 }, [AKEY_ASTERISK]  = { 4, 6 },
    /* kscan row 1 (0x08..0x0F -> r=6): O(08), P(0A), U(0B), RETURN(0C), I(0D), -(0E), =(0F) */
    [AKEY_O]         = { 6, 3 }, [AKEY_P]         = { 6, 4 }, [AKEY_U]         = { 6, 5 },
    [AKEY_RETURN]    = { 6, 1 }, [AKEY_I]         = { 6, 2 }, [AKEY_MINUS]     = { 6, 0 },
    [AKEY_EQUAL]     = { 6, 6 },
    /* kscan row 2 (0x10..0x17 -> r=7): V(10), C(12), B(15), X(16), Z(17), SHIFT(/KR2) */
    [AKEY_V]         = { 7, 3 }, [AKEY_C]         = { 7, 4 }, [AKEY_B]         = { 7, 2 },
    [AKEY_X]         = { 7, 0 }, [AKEY_Z]         = { 7, 6 }, [AKEY_LSHIFT]    = { 7, 8 },
    [AKEY_RSHIFT]    = { 7, 8 },
    /* kscan row 3 (0x18..0x1F -> r=0): 4(18), 3(1A), 6(1B), ESC(1C), 5(1D), 2(1E), 1(1F) */
    [AKEY_4]         = { 0, 3 }, [AKEY_3]         = { 0, 4 }, [AKEY_6]         = { 0, 5 },
    [AKEY_ESC]       = { 0, 1 }, [AKEY_5]         = { 0, 2 }, [AKEY_2]         = { 0, 0 },
    [AKEY_1]         = { 0, 6 }, [AKEY_BREAK]     = { 1, 8 },
    /* kscan row 4 (0x20..0x27 -> r=2): ,(20), SPACE(21), .(22), N(23), M(25), /(26), ATARI(27) */
    [AKEY_COMMA]     = { 2, 3 }, [AKEY_SPACE]     = { 2, 7 }, [AKEY_PERIOD]    = { 2, 4 },
    [AKEY_N]         = { 2, 5 }, [AKEY_M]         = { 2, 2 }, [AKEY_SLASH]     = { 2, 0 },
    [AKEY_ATARI]     = { 2, 6 },
    /* kscan row 5 (0x28..0x2F -> r=3): R(28), E(2A), Y(2B), TAB(2C), T(2D), W(2E), Q(2F) */
    [AKEY_R]         = { 3, 3 }, [AKEY_E]         = { 3, 4 }, [AKEY_Y]         = { 3, 5 },
    [AKEY_TAB]       = { 3, 1 }, [AKEY_T]         = { 3, 2 }, [AKEY_W]         = { 3, 0 },
    [AKEY_Q]         = { 3, 6 }, [AKEY_CTRL]      = { 4, 8 },
    /* kscan row 6 (0x30..0x37 -> r=1): 9(30), 0(32), 7(33), BS(34), 8(35), <(36), >(37), BREAK(/KR2) */
    [AKEY_9]         = { 1, 3 }, [AKEY_0]         = { 1, 4 }, [AKEY_7]         = { 1, 5 },
    [AKEY_BACKSPACE] = { 1, 1 }, [AKEY_8]         = { 1, 2 }, [AKEY_LESS]      = { 1, 0 },
    [AKEY_GREATER]   = { 1, 6 },
    /* kscan row 7 (0x38..0x3F -> r=5): F(38), H(39), D(3A), CAPS(3C), G(3D), S(3E), A(3F) */
    [AKEY_F]         = { 5, 3 }, [AKEY_H]         = { 5, 7 }, [AKEY_D]         = { 5, 4 },
    [AKEY_CAPS]      = { 5, 1 }, [AKEY_G]         = { 5, 2 }, [AKEY_S]         = { 5, 0 },
    [AKEY_A]         = { 5, 6 },
};

/* ------------------------------------------------------------------------ */
/* Sampling (Scope & Logic Probe Statistics)                                 */
/* ------------------------------------------------------------------------ */

static uint8_t sample_analog_video_audio(atari800_t *a, int root_net) {
    net_sim_t *s = &a->sim;
    const sim_net_t *r = &s->nets[root_net];
    if (r->strength == S_Z) return SC_FLOATING;

    int r_clum = (a->pin_mon_lum >= 0) ? s->pins[a->pin_mon_lum].root : -2;
    int r_cvid = (a->pin_mon_vid >= 0) ? s->pins[a->pin_mon_vid].root : -2;
    int r_vcomp = (a->pin_vid_comp >= 0) ? s->pins[a->pin_vid_comp].root : -2;
    int r_cchr = (a->pin_mon_chr >= 0) ? s->pins[a->pin_mon_chr].root : -2;
    int r_caud = (a->pin_mon_aud >= 0) ? s->pins[a->pin_mon_aud].root : -2;
    int r_paud = (a->pin_pokey_aud >= 0) ? s->pins[a->pin_pokey_aud].root : -2;
    int r_rf   = (a->pin_rf_out  >= 0) ? s->pins[a->pin_rf_out].root  : -2;
    int r_rf_raw = (a->p_a203 >= 0) ? s->pins[part_pin(&s->parts[a->p_a203], 5)].root : -2;

    /* 1. Composite Luminance / Composite Video / Modulator Video (COMP_LUM, COMP_VIDEO, MOD_VIDEO, VID_COMP):
     *    Sync tip = 0 (0.0V), Blanking/Black = 4 (0.3V), 16-level Luminance DAC = 4..15 (0.3V..1.0V),
     *    plus 3.58 MHz chroma subcarrier ripple on COMP_VIDEO. */
    if (root_net == r_clum || root_net == r_cvid || root_net == r_vcomp) {
        if (a->p_q102 >= 0 && s->parts[a->p_q102].dead) return SC_FLOATING;
        int sync = (a->pin_vid_sync >= 0) ? net_sim_read(s, a->pin_vid_sync) : 1;
        if (!sync) return SC_ANALOG | (0u << SC_AVAL_SHIFT);
        int lum = (net_sim_read(s, a->pin_vid_lum[0]) << 0) |
                  (net_sim_read(s, a->pin_vid_lum[1]) << 1) |
                  (net_sim_read(s, a->pin_vid_lum[2]) << 2) |
                  (net_sim_read(s, a->pin_vid_lum[3]) << 3);
        int ire = 4 + (lum * 10) / 15;  /* 4..14 */
        if (root_net == r_cvid && r_cchr >= 0 && s->nets[r_cchr].strength >= S_STRONG) {
            int chr = (a->pin_mon_chr >= 0) ? net_sim_read(s, a->pin_mon_chr) : 0;
            if (a->gtia.cur_hue)
                ire += chr ? 1 : -1;
        }
        if (ire < 0) ire = 0;
        if (ire > 15) ire = 15;
        return (uint8_t)(SC_ANALOG | ((unsigned)ire << SC_AVAL_SHIFT) | (ire >= 6 ? SC_LEVEL : 0));
    }

    /* 2. Buffered NTSC Chroma Output (J205 pin 5 COMP_CHROMA / A104 pin 7):
     *    AC-coupled 3.579545 MHz colorburst & active hue carrier centered around 0.5V (level 7..8). */
    if (root_net == r_cchr) {
        int chr = r->level;
        bool active_carrier = a->gtia.cur_hue != 0 || (a->antic.cycle_x >= 7 && a->antic.cycle_x <= 11);
        int v = !active_carrier ? 7 : (chr ? 13 : 2);
        return (uint8_t)(SC_ANALOG | ((unsigned)v << SC_AVAL_SHIFT) | (v >= 8 ? SC_LEVEL : 0));
    }

    /* 3. Monitor Audio / POKEY 4-Channel Audio (J205 pin 3 COMP_AUDIO, A104 pin 1, POKEY pin 37 AUDIO):
     *    Sum of all 4 POKEY DAC channels (0..60) + console speaker click bleed. */
    if (root_net == r_caud || root_net == r_paud) {
        if (root_net == r_caud && a->p_a104 >= 0 && s->parts[a->p_a104].dead) return SC_FLOATING;
        int plev = (!s->parts[a->p_pokey].dead) ? pokey_audio_level(&a->pokey) : 0; /* 0..60 */
        int spk  = (a->pin_consol_spk >= 0) ? net_sim_read(s, a->pin_consol_spk) : 1;
        int v = 2 + (plev * 11) / 60 + (spk ? 0 : 3);
        if (v > 15) v = 15;
        return (uint8_t)(SC_ANALOG | ((unsigned)v << SC_AVAL_SHIFT) | (r->level ? SC_LEVEL : 0));
    }

    /* 4. ASTEC VHF RF TV Output (J203 pin 1 RF_OUT / S203 / A203 pin 5 RF_RAW):
     *    Negative-modulation VHF TV carrier envelope (sync tip = max RF amplitude 0..15,
     *    white pixel = shallow carrier 5..10). */
    if (root_net == r_rf || root_net == r_rf_raw) {
        if (a->p_a203 >= 0 && s->parts[a->p_a203].dead) return SC_FLOATING;
        int sync = (a->pin_vid_sync >= 0) ? net_sim_read(s, a->pin_vid_sync) : 1;
        int lum = (net_sim_read(s, a->pin_vid_lum[0]) << 0) |
                  (net_sim_read(s, a->pin_vid_lum[1]) << 1) |
                  (net_sim_read(s, a->pin_vid_lum[2]) << 2) |
                  (net_sim_read(s, a->pin_vid_lum[3]) << 3);
        int amp = !sync ? 7 : (6 - (lum * 4) / 15); /* envelope half-amplitude 2..7 */
        int carrier = (int)((s->cycle * 2u + (unsigned)a->osc_level) & 1u);
        int v = 8 + (carrier ? amp : -amp);
        if (v < 0) v = 0;
        if (v > 15) v = 15;
        return (uint8_t)(SC_ANALOG | ((unsigned)v << SC_AVAL_SHIFT) | (carrier ? SC_LEVEL : 0));
    }

    return 0;
}

static void sample_step(atari800_t *a) {
    net_sim_t *s = &a->sim;
    uint8_t sc = 0;
    if (a->scope_pin >= 0 && a->scope_pin < s->npins) {
        const sim_pin_t *p = &s->pins[a->scope_pin];
        if (p->fault == PF_OPEN) {
            int st = p->drive >> 1;
            if (st == S_Z || s->parts[p->part].dead)
                sc = (p->flags & PIN_TTL) ? SC_LEVEL : SC_FLOATING;
            else
                sc = (p->drive & 1) ? SC_LEVEL : 0;
        } else if (p->root >= 0) {
            uint8_t ana = sample_analog_video_audio(a, p->root);
            if (ana) {
                sc = ana;
            } else {
                const sim_net_t *r = &s->nets[p->root];
                if (r->level)           sc |= SC_LEVEL;
                if (r->strength == S_Z) sc |= SC_FLOATING;
                if (r->contention)      sc |= SC_FIGHT;
            }
        }
    }
    a->scope[a->scope_pos++ & (SCOPE_SAMPLES - 1)] = sc;

    /* Sample logic-probe statistics every 97 substeps (coprime to 4 steps/cycle
     * and 114 cycles/scanline so every clock phase is sampled uniformly without
     * burning 7M full-board scans per second.). `--nets` sets full_net_stats. */
    if (!a->full_net_stats && --a->st_countdown > 0) return;
    a->st_countdown = 97;
    net_sim_wake_erratic(s);

    for (int i = 0; i < s->nnets; i++) {
        const sim_net_t *r = &s->nets[s->nets[i].root];
        if (r->contention)           a->st_fight[i]++;
        else if (r->strength == S_Z) a->st_float[i]++;
        else if (r->level)           a->st_hi[i]++;
        else                         a->st_lo[i]++;
    }
    if (a->pin_stats) {
        for (int i = 0; i < s->npins; i++) {
            drive_t d = s->pins[i].drive;
            int st = d >> 1;
            if (st == S_Z)         a->pst_off[i]++;
            else if (st == S_PULL) a->pst_weak[i]++;
            else if (d & 1)        a->pst_hi[i]++;
            else                   a->pst_lo[i]++;
        }
    }
}

/* ------------------------------------------------------------------------ */
/* One 1.7897725 MHz Bus Cycle (4 Oscillator Half-Periods)                   */
/* ------------------------------------------------------------------------ */

/* ------------------------------------------------------------------------ */
/* ANTIC cycle trace (for comparison against a reference ANTIC)              */
/* ------------------------------------------------------------------------ */
/* Enabled with A800HW_ANTIC_TRACE=path:start_frame:frames. Recording starts at
 * the top of frame `start_frame` (scanline 0, cycle 0) and covers `frames`
 * frames. File layout (little endian):
 *   "ANTR" u32 version
 *   seed registers: dmactl chactl dlist_lo dlist_hi hscrol vscrol pmbase chbase nmien
 *   65536 bytes: memory as ANTIC DMA sees it at the start
 *   per cycle, 12 bytes:
 *     u16 scan_y, u8 cycle_x, u8 dma_kind, u16 dma_addr, u8 an_phi1, u8 an_phi2,
 *     u8 flags (1 NMI low, 2 WSYNC halt, 4 CPU write), u8 write_data, u16 write_addr */
static struct {
    FILE *f;
    long  start_frame, end_frame, frame;
    bool  armed, active;
} g_atrace;

static void antic_trace_setup(void) {
    if (g_atrace.armed) return;
    const char *env = getenv("A800HW_ANTIC_TRACE");
    g_atrace.armed = true;                 /* look once, not on every cycle */
    if (!env) return;
    char path[1024];
    long start = 0, frames = 0;
    const char *c1 = strchr(env, ':');
    const char *c2 = c1 ? strchr(c1 + 1, ':') : NULL;
    if (!c1 || !c2 || (size_t)(c1 - env) >= sizeof(path)) {
        fprintf(stderr, "A800HW_ANTIC_TRACE: expected path:start_frame:frames\n");
        g_atrace.armed = true;
        return;
    }
    memcpy(path, env, (size_t)(c1 - env));
    path[c1 - env] = 0;
    start = strtol(c1 + 1, NULL, 10);
    frames = strtol(c2 + 1, NULL, 10);
    g_atrace.f = fopen(path, "wb");
    if (!g_atrace.f) perror(path);
    g_atrace.start_frame = start;
    g_atrace.end_frame = start + frames;
    g_atrace.armed = true;
}

static uint8_t antic_trace_mem(const atari800_t *a, uint16_t addr) {
    if (addr >= 0xD800u) return a->os_rom[addr - 0xD800u];
    if (addr >= 0xC000u) return 0xFF;
    return atari800_dram_peek(a, addr);
}

static void antic_trace_cycle(atari800_t *a) {
    if (!g_atrace.armed) antic_trace_setup();
    if (!g_atrace.f) return;
    const antic_t *an = &a->antic;
    if (!g_atrace.active) {
        if (g_atrace.frame < g_atrace.start_frame || an->scan_y != 0 || an->cycle_x != 0) return;
        g_atrace.active = true;
        uint32_t ver = 1;
        fwrite("ANTR", 1, 4, g_atrace.f);
        fwrite(&ver, 4, 1, g_atrace.f);
        uint8_t seed[9] = { an->dmactl, an->chactl, (uint8_t)an->dlist, (uint8_t)(an->dlist >> 8),
                            an->hscrol, an->vscrol, an->pmbase, an->chbase, an->nmien };
        fwrite(seed, 1, sizeof(seed), g_atrace.f);
        for (uint32_t ad = 0; ad < 0x10000u; ad++) fputc(antic_trace_mem(a, (uint16_t)ad), g_atrace.f);
    }
    bool wr = a->cpu_ticked && !(a->cpu_pins & M6502_RW);
    uint16_t waddr = wr ? M6502_GET_ADDR(a->cpu_pins) : 0;
    uint8_t rec[12] = {
        (uint8_t)an->scan_y, (uint8_t)(an->scan_y >> 8), (uint8_t)an->cycle_x, (uint8_t)an->dma_kind,
        (uint8_t)an->dma_addr, (uint8_t)(an->dma_addr >> 8), an->an_phi1, an->an_phi2,
        (uint8_t)((an->nmi_pulse ? 1 : 0) | (an->wsync_halt ? 2 : 0) | (wr ? 4 : 0)),
        wr ? M6502_GET_DATA(a->cpu_pins) : 0, (uint8_t)waddr, (uint8_t)(waddr >> 8)
    };
    fwrite(rec, 1, sizeof(rec), g_atrace.f);
}

static void antic_trace_frame_end(void) {
    g_atrace.frame++;
    if (g_atrace.active && g_atrace.frame >= g_atrace.end_frame) {
        fclose(g_atrace.f);
        g_atrace.f = NULL;
        g_atrace.active = false;
    }
}

/* CPU instruction trace: A800HW_CPU_TRACE=path:start_frame:frames writes one text line per
 * instruction fetched in those frames, on either path: frame, cycle in the frame, PC, A X Y S P,
 * the PIA's port B pins as driven (output bits; inputs read 1 through the pull-ups), and ANTIC's
 * scan line and cycle at the fetch. */
static struct { FILE *f; long from, to; bool looked; } g_ctrace;
static void cpu_trace_op(const atari800_t *a) {
    if (!g_ctrace.looked) {
        g_ctrace.looked = true;
        const char *env = getenv("A800HW_CPU_TRACE");
        if (!env) return;
        char path[1024];
        const char *c1 = strchr(env, ':'), *c2 = c1 ? strchr(c1 + 1, ':') : NULL;
        if (!c1 || !c2 || (size_t)(c1 - env) >= sizeof(path)) {
            fprintf(stderr, "A800HW_CPU_TRACE: expected path:start_frame:frames\n");
            return;
        }
        memcpy(path, env, (size_t)(c1 - env));
        path[c1 - env] = 0;
        g_ctrace.from = strtol(c1 + 1, NULL, 10);
        g_ctrace.to = g_ctrace.from + strtol(c2 + 1, NULL, 10);
        g_ctrace.f = fopen(path, "w");
        if (!g_ctrace.f) perror(path);
    }
    if (!g_ctrace.f) return;
    long frame = (long)(a->sim.cycle / (uint64_t)a->frame_cycles);
    if (frame < g_ctrace.from) return;
    if (frame >= g_ctrace.to) { fclose(g_ctrace.f); g_ctrace.f = NULL; return; }
    fprintf(g_ctrace.f, "%ld %d %04X %02X %02X %02X %02X %02X %02X %d %d\n", frame,
            (int)(a->sim.cycle % (uint64_t)a->frame_cycles), a->op_pc, a->cpu.A, a->cpu.X, a->cpu.Y, a->cpu.S,
            a->cpu.P, (uint8_t)(a->pia.orb | (uint8_t)~a->pia.ddrb), a->antic.scan_y, a->antic.cycle_x);
}

#define XEX_TRAP 13     /* offset of the copy routine's idle loop */
static void xex_stage_next(atari800_t *a);

static void step_cpu_core(atari800_t *a) {
    net_sim_t *s = &a->sim;
    sim_part_t *p = &s->parts[a->p_cpu];
    a->cpu_ticked = false;

    /* If 6502 is dead/removed, or its PHI0 pin (37) did not see BOTH low and
     * high in the previous cycle (e.g. Z301C gated PHI0 off for ANTIC DMA, or
     * crystal X101 / Z301 / ANTIC clock is broken.), the 6502 stays frozen. */
    if (p->dead) {
        a->cpu_running = false;
        return;
    }
    bool got_clock = (a->seen_phi0 == 0x03);
    a->seen_phi0 = 0;
    if (!got_clock) return;

    a->cpu_running = true;
    if (!pin_in(s, p, 40)) {    /* /RESET low */
        a->cpu_in_reset = true;
        return;
    }
    if (a->cpu_in_reset) {
        a->cpu_in_reset = false;
        a->cpu_pins |= M6502_RES;
    }

    uint64_t pins = a->cpu_pins & ~(M6502_IRQ | M6502_NMI | M6502_RDY);
    if (!pin_in(s, p, 4)) pins |= M6502_IRQ;    /* /IRQ pin 4 active low */
    if (!pin_in(s, p, 6)) pins |= M6502_NMI;    /* /NMI pin 6 active low */
    if (!pin_in(s, p, 2)) pins |= M6502_RDY;    /* RDY  pin 2 low -> halt on read */
    if (a->xex_active && !a->pending_jump && (pins & M6502_SYNC) &&
        M6502_GET_ADDR(pins) == (uint16_t)(a->xex_base + XEX_TRAP))
        xex_stage_next(a);
    if (a->pending_jump && (pins & M6502_SYNC)) {
        /* At a SYNC boundary right BEFORE m6502_tick(), `pins` normally holds
         * the opcode just fetched on the bus; substitute the opcode at `jump_addr`
         * and point PC to `jump_addr` so m6502_tick() decodes and advances `PC++`. */
        a->pending_jump = false;
        a->cpu.PC = a->jump_addr;
        M6502_SET_ADDR(pins, a->jump_addr);
        M6502_SET_DATA(pins, atari800_dram_peek(a, a->jump_addr));
    }
    a->cpu_pins = m6502_tick(&a->cpu, pins);
    a->cpu_ticked = true;
    if (a->cpu_pins & M6502_SYNC) {     /* opcode fetch: a new instruction starts here */
        a->op_pc = M6502_GET_ADDR(a->cpu_pins);
        a->pc_hist[a->pc_hist_pos++ & 15] = a->op_pc;
        a->instr_count++;
        cpu_trace_op(a);
    }
    net_sim_mark_dirty(s, a->p_cpu);
}

#ifdef HAVE_VBXE
#include "vbxe_board.c"
#endif

/* Halfway through PHI2 ANTIC puts on /HALT (pin 9) whether it takes the next cycle, as the chip does: the
 * CPU side takes the level in when this cycle ends. What ANTIC will do is found by running a copy
 * of it to the start of that cycle; nothing written to ANTIC in this cycle can change it. */
static void antic_announce_halt(atari800_t *a, sim_part_t *p_an) {
    net_sim_t *s = &a->sim;
    if (p_an->dead || !pin_in(s, p_an, 36)) return;
    antic_t nx = a->antic;
    if (nx.halt_active || nx.virt_active) antic_complete_dma(&nx, (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8));
    antic_end_cycle(&nx);
    antic_begin_cycle(&nx, pin_in(s, p_an, 6), pin_in(s, p_an, 4));
    a->halt_told = (uint8_t)nx.halt_active;
    pin_out(s, p_an, 9, DRV_BIT(!nx.halt_active));
}

static void step_osc_half(atari800_t *a, int osc_lvl, int antic_phi0, uint8_t antic_an) {
    net_sim_t *s = &a->sim;
    a->osc_level = osc_lvl;

    /* 1. X101 crystal drives OSC (unless X101 is opened or shorted.) */
    if (a->xl) {
        /* 800XL: Q8's collector drives OSC from the solved oscillator (atari800xl.c). */
        if (a->p_q8 >= 0) net_sim_mark_dirty(s, a->p_q8);
    } else {
        sim_part_t *px = &s->parts[a->p_x101];
        drive_t xdrv = (px->rfault == RF_OPEN)  ? DRV_Z :
                       (px->rfault == RF_SHORT) ? DRV_LO : DRV_BIT(osc_lvl);
        pin_out(s, px, 2, xdrv);
    }

    /* 2. ANTIC outputs PHI0 (pin 34) and AN0..2 (pins 2, 3, 5) ONLY if ANTIC is alive
     *    and receives FPHI0 clock on pin 35. */
    sim_part_t *pa = &s->parts[a->p_antic];
    if (!pa->dead) {
        if (!pin_in(s, pa, 36)) {
            antic_reset(&a->antic);
        }
        pin_out(s, pa, 34, DRV_BIT(antic_phi0));
        pin_out(s, pa, 2,  DRV_BIT((antic_an >> 0) & 1));
        pin_out(s, pa, 3,  DRV_BIT((antic_an >> 1) & 1));
        pin_out(s, pa, 5,  DRV_BIT((antic_an >> 2) & 1));
    }

    /* 3. Settle combinational logic, then commit sequential latches/DRAMs/74LS74/delays,
     *    then settle their updated outputs. */
    net_sim_settle(s);
    net_sim_commit(s);
    net_sim_settle(s);

    /* Record what 6502 saw on its physical PHI0 pin (37) */
    if (!s->parts[a->p_cpu].dead) {
        int cphi0 = pin_in(s, &s->parts[a->p_cpu], 37);
        a->seen_phi0 |= (uint8_t)(1u << (cphi0 & 1));
    }

#ifdef HAVE_VBXE
    /* The VBXE's own clock: two periods in this half of the color clock. */
    if (a->vb.fitted) {
        int step = antic_phi0 * 2 + !osc_lvl;
        vbxe_board_clock(a, a->antic.cycle_x * 8 + step * 2, a->antic.scan_y);
    }
#endif
}

/* The PAL GTIA makes chroma from a 4.43 MHz clock on its PAL pin. That clock comes from
 * the board's own crystal oscillator; a board without one gives a PAL GTIA nothing to work with. */
static bool pal_subcarrier_ok(const atari800_t *a) {
    const net_sim_t *s = &a->sim;
    return a->xe && a->p_pal_y2 >= 0 && !s->parts[a->p_pal_y2].removed && !s->parts[a->p_pal_y2].dead;
}

static void render_physical_video_clock(atari800_t *a, uint16_t cols, int scan_y, int cclk) {
    net_sim_t *s = &a->sim;
    /* Check physical Monitor DIN-5 jack J205 (pin 1 = COMP_LUM, pin 2 = GND, pin 4 = COMP_VIDEO, pin 5 = COMP_CHROMA).
     * Lifting BOTH J205.1 (COMP_LUM) and J205.4 (COMP_VIDEO), or opening the J115<->J201 umbilical,
     * disconnects video/sync to the monitor. */
    bool mon_gnd_ok = a->pin_mon_gnd < 0 || (s->pins[a->pin_mon_gnd].fault == PF_OK &&
                      s->pins[a->pin_mon_gnd].root >= 0 &&
                      s->nets[s->pins[a->pin_mon_gnd].root].strength >= S_STRONG);
    bool lum_connected = a->pin_mon_lum < 0 || (s->pins[a->pin_mon_lum].fault == PF_OK &&
                         s->pins[a->pin_mon_lum].root >= 0 &&
                         s->nets[s->pins[a->pin_mon_lum].root].strength >= S_STRONG);
    bool vid_connected = a->pin_mon_vid < 0 || (s->pins[a->pin_mon_vid].fault == PF_OK &&
                         s->pins[a->pin_mon_vid].root >= 0 &&
                         s->nets[s->pins[a->pin_mon_vid].root].strength >= S_STRONG);
    bool mon_vid_ok = mon_gnd_ok && (lum_connected || vid_connected);

    /* Sample physical composite sync (A103 pin 6 -> VID_SYNC -> J205) and buffered chroma (A104 pin 7 -> COMP_CHROMA -> J205 pin 5) */
    int vsync_lvl = (mon_vid_ok && a->pin_vid_sync >= 0) ? net_sim_read(s, a->pin_vid_sync) : 1;
    int col_lvl   = (a->pin_mon_chr >= 0 && s->pins[a->pin_mon_chr].fault == PF_OK)
                    ? net_sim_read(s, a->pin_mon_chr) : 0;
    if (vsync_lvl) a->seen_csync_hi = true;
    else { a->seen_csync_lo = true; a->sync_watchdog = 0; }
    if (col_lvl) a->seen_col_hi = true;
    else         a->seen_col_lo = true;

    /* Sample physical 4-bit luminance DAC at output of CD4050 A103 (VID_LUM0..3).
     * If any R302..R305 pull-up is opened, or a LUM trace is shorted to GND/+5V,
     * or A103 is pulled from its socket, the real defective luminance appears on screen. */
    uint8_t bus_lum = (uint8_t)(
        (net_sim_read(s, a->pin_vid_lum[0]) << 0) |
        (net_sim_read(s, a->pin_vid_lum[1]) << 1) |
        (net_sim_read(s, a->pin_vid_lum[2]) << 2) |
        (net_sim_read(s, a->pin_vid_lum[3]) << 3));

    /* Chroma reaches monitor J205 pin 5 ONLY if GTIA pin 21, A104 op-amp (+12V), and J205.5 are all intact. */
    bool a104_ok = a->p_a104 < 0 || !s->parts[a->p_a104].dead;
    bool j205_chr_ok = a->pin_mon_chr < 0 || (s->pins[a->pin_mon_chr].fault == PF_OK &&
                       s->pins[a->pin_mon_chr].root >= 0 &&
                       s->nets[s->pins[a->pin_mon_chr].root].strength >= S_STRONG);
    bool col_ok = a->pin_vid_col >= 0 && s->pins[a->pin_vid_col].fault == PF_OK &&
                  !s->parts[a->p_gtia].dead && a104_ok && j205_chr_ok &&
                  (a->seen_col_hi || (cols & 0xF0F0u) == 0);
    /* Wait: on the very first colored pixel of a frame, seen_col_hi may just be turning true on this cycle:
     * check GTIA pin 17 (+12V DEL) & A104 & J205.5 directly so the first colored pixel has no 1-pixel lag. */
    bool del12_ok = gtia_delay_ok(a, s);
    col_ok = a->pin_vid_col >= 0 && s->pins[a->pin_vid_col].fault == PF_OK &&
             !s->parts[a->p_gtia].dead && del12_ok && a104_ok && j205_chr_ok;

    uint8_t c0 = (uint8_t)(cols & 0xFFu);
    uint8_t c1 = (uint8_t)(cols >> 8);
    uint8_t expected_lum0 = c0 & 0x0Fu;
    uint8_t lum_xor = (uint8_t)((bus_lum ^ expected_lum0) & 0x0Fu);
    c0 = (uint8_t)(((col_ok ? (c0 & 0xF0u) : 0u)) | ((c0 ^ lum_xor) & 0x0Fu));
    c1 = (uint8_t)(((col_ok ? (c1 & 0xF0u) : 0u)) | ((c1 ^ lum_xor) & 0x0Fu));

    /* Feed the TV: what actually leaves the monitor jack and the RF modulator this color clock. */
    if (a->vtap) {
        bool rf_ok = a->xl ? xl_rf_ok(a) :
                     (a->p_a203 < 0 || !s->parts[a->p_a203].dead) &&
                     (a->pin_rf_out < 0 || s->pins[a->pin_rf_out].fault == PF_OK);
        int raw_sync = (a->pin_vid_sync >= 0) ? net_sim_read(s, a->pin_vid_sync) : 1;
        uint32_t rec = (uint32_t)c0 | ((uint32_t)c1 << 8);
        if (!raw_sync) rec |= VTAP_SYNC;
        bool sc_ok = !a->pal || pal_subcarrier_ok(a);
        if (col_ok && sc_ok && raw_sync && cclk - GTIA_PIPE >= 20 && cclk - GTIA_PIPE < 28) rec |= VTAP_BURST;
        if (a->pal && (scan_y & 1)) rec |= VTAP_PAL_ODD;
        if (!sc_ok) rec |= VTAP_NO_SC;
        if (mon_vid_ok) rec |= VTAP_MON_OK;
        if (rf_ok) rec |= VTAP_RF_OK;
        uint32_t w = a->vtap_wr;
        a->vtap[w & (VTAP_SIZE - 1)] = rec;
        __atomic_store_n(&a->vtap_wr, w + 1, __ATOMIC_RELEASE);
    }

    int out_y = scan_y - 8;
    int out_x = (cclk - GTIA_PIPE - 34) * 2;     /* GTIA sends the clock before */
    if (out_y < 0 || out_y >= GTIA_SCREEN_H || out_x < 0 || out_x + 1 >= GTIA_SCREEN_W)
        return;

    uint32_t *row = a->screen + out_y * GTIA_SCREEN_W + out_x;
    row[0] = (a->pal ? gtia_pal_palette_tbl : gtia_ntsc_palette_tbl)[c0];
    row[1] = (a->pal ? gtia_pal_palette_tbl : gtia_ntsc_palette_tbl)[c1];
}

static void push_audio_sample(atari800_t *a, float sample);
static void audio_emit(atari800_t *a, float sample);

static void sample_audio_cycle(atari800_t *a) {
    /* Downsample 1.789773 MHz PHI2 audio to 44,100 Hz (~40.5844 cycles/sample), averaging
     * every cycle so POKEY's ultrasonic tones do not alias into the audible band. */
    if (a->xl) { push_audio_sample(a, xl_audio_sample(a)); return; }
    net_sim_t *s = &a->sim;
    float sample = 0.0f;

    /* 1. Monitor Audio Out (POKEY AUD pin 37 -> A104 op-amp -> J115.2 -> J201.2 -> J205 DIN pin 3.):
     *    Pulling POKEY, pulling A104, losing +12V (A201), or lifting J205.3 cuts monitor audio. */
    bool a104_ok = a->p_a104 < 0 || !s->parts[a->p_a104].dead;
    bool j205_aud_ok = a->pin_mon_aud < 0 || (s->pins[a->pin_mon_aud].fault == PF_OK &&
                       s->pins[a->pin_mon_aud].root >= 0 &&
                       s->nets[s->pins[a->pin_mon_aud].root].strength >= S_STRONG);
    if (!s->parts[a->p_pokey].dead && a->pin_pokey_aud >= 0 &&
        s->pins[a->pin_pokey_aud].fault == PF_OK && a104_ok && j205_aud_ok) {
        sample += (float)pokey_audio_level(&a->pokey) * (0.55f / 60.0f);
    }

    /* 2. Atari 800 internal console speaker (GTIA pin 15 CON_S3 -> Q101 -> J105 pin 2.):
     *    Every keyclick and boot beep toggles CON_S3 on the physical netlist. */
    if (a->pin_consol_spk >= 0 && s->pins[a->pin_consol_spk].fault == PF_OK) {
        int spk = net_sim_read(s, a->pin_consol_spk);
        sample += spk ? 0.18f : 0.0f;
    }
    push_audio_sample(a, sample);
}

/* 64-tap Blackman-windowed sinc, 15 kHz corner at 63,920 Hz (Altirra uses 15 kHz with a
 * longer filter at the same rate). Built on first use. */
static float g_audio_fir[64];
static void audio_fir_init(void) {
    if (g_audio_fir[31] != 0.0f) return;
    const double fc = 15000.0 / 63920.0, pi = 3.14159265358979323846;
    double sum = 0.0;
    for (int i = 0; i < 64; i++) {
        double n = i - 31.5;
        double sinc = sin(2.0 * pi * fc * n) / (pi * n);
        double w = 0.42 - 0.5 * cos(2.0 * pi * (i + 0.5) / 64.0) + 0.08 * cos(4.0 * pi * (i + 0.5) / 64.0);
        g_audio_fir[i] = (float)(sinc * w);
        sum += g_audio_fir[i];
    }
    for (int i = 0; i < 64; i++) g_audio_fir[i] = (float)(g_audio_fir[i] / sum);
}

static void push_audio_sample(atari800_t *a, float sample) {
    a->audio_acc += sample;
    if (++a->audio_acc_n < 28) return;
    float box = a->audio_acc / 28.0f;
    a->audio_acc = 0.0f;
    a->audio_acc_n = 0;

    audio_fir_init();
    a->audio_fir_hist[a->audio_fir_pos] = box;
    a->audio_fir_pos = (a->audio_fir_pos + 1) & 63;
    float y = 0.0f;
    for (int i = 0; i < 64; i++) y += g_audio_fir[i] * a->audio_fir_hist[(a->audio_fir_pos + i) & 63];
    a->audio_y_prev = a->audio_y_cur;
    a->audio_y_cur = y;

    /* Resample 63,920 Hz to 44,100 Hz: emit every output that falls between the two newest. */
    const double step = (a->cpu_hz / 28.0) / 44100.0;
    while (a->audio_rs_phase < 1.0) {
        float out = a->audio_y_prev + (float)a->audio_rs_phase * (a->audio_y_cur - a->audio_y_prev);
        a->audio_rs_phase += step;
        audio_emit(a, out);
    }
    a->audio_rs_phase -= 1.0;
}

static void audio_emit(atari800_t *a, float sample) {
    /* AC coupling at about 6.5 Hz (1 - 2 pi 6.45 / 44100), as Altirra. */
    float hp = sample - a->audio_hp_prev + 0.99908f * a->audio_lp;
    a->audio_hp_prev = sample;
    a->audio_lp = hp;
    if (a->audio_muted) hp = 0.0f;

    uint32_t wr = a->audio_wr;
    uint32_t rd = __atomic_load_n(&a->audio_rd, __ATOMIC_ACQUIRE);
    if (wr - rd < AUDIO_RING_SIZE - 1) {
        a->audio_ring[wr & (AUDIO_RING_SIZE - 1)] = hp;
        __atomic_store_n(&a->audio_wr, wr + 1, __ATOMIC_RELEASE);
    }
}

/* ------------------------------------------------------------------------ */
/* Fast path                                                                 */
/* ------------------------------------------------------------------------ */
/* While nothing on the board is faulted, the same chip cores (6502, ANTIC, GTIA, POKEY,
 * PIA) run against a plain memory map instead of through the netlist, in the
 * same order the pin-level loop below uses. Any fault or pulled part switches back to the
 * pin-level loop, with RAM copied into the 4116s first. */

static uint8_t dram_peek_chips(const atari800_t *a, uint16_t addr);
static void dram_poke_chips(atari800_t *a, uint16_t addr, uint8_t val);

/* POKEY keyboard scan code -> keyboard matrix (same wiring as key_matrix above). */
static const uint8_t kscan_row[8] = { 4, 6, 7, 0, 2, 3, 1, 5 };
static const uint8_t kscan_col[8] = { 3, 7, 4, 5, 1, 2, 0, 6 };

static bool board_is_healthy(const atari800_t *a) {
    const net_sim_t *s = &a->sim;
    for (int i = 0; i < s->npins; i++)
        if (s->pins[i].fault != PF_OK) return false;
    for (int i = 0; i < s->nparts; i++) {
        const sim_part_t *p = &s->parts[i];
        if (p->rfault != RF_OK) return false;
        if (!p->removed) continue;
        /* Parts on the left cartridge PCB are fitted to match the cartridge, not faults. */
        bool cart_fitting = i == a->p_left_cart || i == a->p_right_cart || i == a->p_lc_edge ||
                            !strncmp(p->ref, "LC_", 3);
        bool vbxe_fitting = a->vb.fitted && i == a->p_xe_ya1;    /* the crystal comes out for VBXE */
        bool emmu_fitting = a->xe_custom_emmu && i == a->p_xe_u35;  /* no U35 beside the custom EMMU */
        if (!cart_fitting && !vbxe_fitting && !emmu_fitting && !xs_empty_ok(a, i)) return false;
    }
    for (int c = 0; c < CARD_COUNT; c++)
        if (a->card_removed[c]) return false;
    /* 130XE sockets: the fast path makes its cycles on them only when none holds the board's own
     * chip beside a plug or an empty socket; any other mix is settled by the nets */
    if (a->xs_any && !a->xs_fast) return false;
    const int core[] = { a->p_cpu, a->p_antic, a->p_gtia, a->p_pokey, a->p_pia };
    for (int k = 0; k < 5; k++)
        if (core[k] < 0 || s->parts[core[k]].dead) return false;
    return true;
}

static void fast_scan_keys(atari800_t *a) {
    memset(a->kgrid, 0, sizeof(a->kgrid));
    a->kmod_rows = 0;
    for (int k = 1; k < AKEY_COUNT; k++) {
        if (!a->keys[k]) continue;
        int r = key_matrix[k][0], c = key_matrix[k][1];
        if (c == 8) a->kmod_rows |= (uint8_t)(1u << r);
        else        a->kgrid[r] |= (uint8_t)(1u << c);
    }
}

static void fast_enter(atari800_t *a) {
    for (int k = 0; k < a->nslots; k++)
        if (a->ports[k].link) slot_idle(a, k);
    slot_straps(a);
    if (!a->fram) a->fram = calloc(0x10000, 1);     /* 48K on the 800, 64K on the XL */
    bool board_ram = !a->xs_any || a->xs_board_ram;   /* 130XE: the DRAMs are the board's own */
    if (a->xl && board_ram)
        for (uint32_t ad = 0; ad < 0x10000u; ad++) a->fram[ad] = xl_dram_peek(a, (uint16_t)ad);
    if (a->xe && board_ram) xe_ext_load(a);
    a->fast_board_ram = board_ram;
    if (!a->xl)
        for (uint32_t ad = 0; ad < 0xC000u; ad++) a->fram[ad] = dram_peek_chips(a, (uint16_t)ad);
    a->fast_cpu_clock = (a->seen_phi0 == 0x03);
    a->xc_valid = false;                /* the pin-level path ran: learn the sockets again */
    a->fast_active = true;
}

static void fast_leave(atari800_t *a) {
    a->fast_active = false;
    for (int k = 0; k < a->nslots; k++) net_sim_mark_dirty(&a->sim, a->slot[k].part);
    /* What fast_enter copied goes back, whatever the sockets hold now: a fault that pulls a DRAM
     * is applied (xs_update) before the switch to pin level, and the RAM the fast path wrote is
     * still the board's own. */
    bool board_ram = a->fast_board_ram;
    if (a->xl && board_ram)
        for (uint32_t ad = 0; ad < 0x10000u; ad++) xl_dram_poke(a, (uint16_t)ad, a->fram[ad]);
    if (a->xe && board_ram) xe_ext_store(a);
    if (!a->xl)
        for (uint32_t ad = 0; ad < 0xC000u; ad++) dram_poke_chips(a, (uint16_t)ad, a->fram[ad]);
    a->seen_phi0 = a->fast_cpu_clock ? 0x03 : 0;
    atari800_rebuild(a);     /* re-drive every net from the chips' current state */
    /* ANTIC puts /HALT out a cycle ahead. The fast path has no pin for that, so tell the CPU side now
     * whether ANTIC takes the first pin-level cycle; otherwise both would drive the bus in it. */
    net_sim_t *s = &a->sim;
    sim_part_t *p_an = &s->parts[a->p_antic];
    if (!p_an->dead && pin_in(s, p_an, 36)) {
        antic_t nx = a->antic;      /* the fast path left ANTIC at the end of its last cycle */
        antic_begin_cycle(&nx, pin_in(s, p_an, 6), pin_in(s, p_an, 4));
        a->halt_told = (uint8_t)nx.halt_active;
        pin_out(s, p_an, 9, DRV_BIT(!nx.halt_active));
        net_sim_settle(s);
    }
}

/* The 800XL's PORTB as the MMU sees it: outputs where DDRB says so, else the pull-ups. */
static inline uint8_t fast_xl_portb(const atari800_t *a) {
    return (uint8_t)((a->pia.orb & a->pia.ddrb) | (uint8_t)~a->pia.ddrb);
}

/* The MMU's selects for a CPU or ANTIC address on the 800XL (no cartridge, no PBI device). */
static inline uint8_t fast_xl_sel(const atari800_t *a, uint16_t ad) {
    uint8_t pb = fast_xl_portb(a);
    /* a cartridge in the slot holds RD5 high, and RD4 too when it is a 16K one */
    return xl_mmu_decode(ad, (pb >> 7) & 1, a->f_rd4, a->f_rd5, pb & 1, true, (pb >> 1) & 1, true);
}

/* The RAM byte a CPU or ANTIC access reaches: on the 130XE, $4000-$7FFF may be in the
 * extended bank (PORTB bits 2-3 pick which 16K; bit 4 is the CPU's switch, bit 5 ANTIC's). */
static inline uint8_t *fast_ram(const atari800_t *a, uint16_t ad, bool antic) {
    if (a->xe) {
        uint8_t pb = fast_xl_portb(a);
        if (xe_bank_access(ad, pb, antic))
            return &a->xe_ext[(((pb >> 2) & 3u) << 14) | (ad & 0x3FFFu)];
    }
    return &a->fram[ad];
}

static inline uint8_t fast_mem(const atari800_t *a, uint16_t ad, bool antic) {
    if (a->xl) {
        uint8_t sel = fast_xl_sel(a, ad);
        if (sel & XL_SEL_OS)    return a->xl_os_rom[ad & 0x3FFFu];   /* U5: A0-A13 */
        if (sel & XL_SEL_BASIC) return a->xl_basic_rom[ad & 0x1FFFu];
        if (sel & (XL_SEL_S4 | XL_SEL_S5)) return fast_cart(a, ad);
        if (sel & XL_SEL_IO) return 0xFF;
        return *fast_ram(a, ad, antic);
    }
    if (ad < 0xC000u) {
        if (ad >= 0xA000u ? a->f_rd5 : (ad >= 0x8000u && a->f_rd4)) return fast_cart(a, ad);
        return a->fram[ad];
    }
    if (ad >= 0xD800u) return a->os_rom[ad - 0xD800u];
    return 0xFF;
}

static inline uint8_t fast_trig_pins(const atari800_t *a) {
    uint8_t t = a->xl && !a->f_rd5 ? 0x07 : 0x0F;   /* 800XL: T3 is RD5, low with no cartridge */
    for (int i = 0; i < 4; i++)
        if (a->joy[i] & JOY_FIRE) t &= (uint8_t)~(1u << i);
    return t;
}

static inline uint8_t fast_consol_pins(const atari800_t *a) {
    uint8_t c = a->gtia.consol_out & 0x0F;
    if (a->console_sw[CON_SW_START])  c &= (uint8_t)~1u;
    if (a->console_sw[CON_SW_SELECT]) c &= (uint8_t)~2u;
    if (a->console_sw[CON_SW_OPTION]) c &= (uint8_t)~4u;
    return c;
}

/* The PIA's RS1 is on A0 and RS0 on A1: $D301 is port B, $D302 is PACTL. */
static inline uint8_t pia_rs(uint16_t addr) {
    return (uint8_t)(((addr & 1) << 1) | ((addr >> 1) & 1));
}

static inline uint8_t fast_pia_pa(const atari800_t *a) {
    uint8_t v = (uint8_t)((a->pia.ora & a->pia.ddra) | (uint8_t)~a->pia.ddra);
    return (uint8_t)(v & ~((a->joy[0] & 0x0F) | (a->joy[1] & 0x0F) << 4));
}

static inline uint8_t fast_pia_pb(const atari800_t *a) {
    uint8_t v = (uint8_t)((a->pia.orb & a->pia.ddrb) | (uint8_t)~a->pia.ddrb);
    if (a->xl) return v;                /* PORTB is memory control on the XL, no ports 3-4 */
    return (uint8_t)(v & ~((a->joy[2] & 0x0F) | (a->joy[3] & 0x0F) << 4));
}

static void fast_video(atari800_t *a, uint16_t cols, int scan_y, int cclk) {
    bool sync = a->gtia.cur_csync;
    if (sync) { a->seen_csync_lo = true; a->sync_watchdog = 0; }
    else      a->seen_csync_hi = true;
    a->seen_col_hi = a->seen_col_lo = true;
    uint8_t c0 = (uint8_t)(cols & 0xFFu), c1 = (uint8_t)(cols >> 8);
    if (a->vtap) {
        uint32_t rec = (uint32_t)c0 | ((uint32_t)c1 << 8) | VTAP_MON_OK | VTAP_RF_OK;
        if (sync) rec |= VTAP_SYNC;
        else if (cclk - GTIA_PIPE >= 20 && cclk - GTIA_PIPE < 28 && (!a->pal || pal_subcarrier_ok(a))) rec |= VTAP_BURST;
        if (a->pal && (scan_y & 1)) rec |= VTAP_PAL_ODD;
        if (a->pal && !pal_subcarrier_ok(a)) rec |= VTAP_NO_SC;
        uint32_t w = a->vtap_wr;
        a->vtap[w & (VTAP_SIZE - 1)] = rec;
        __atomic_store_n(&a->vtap_wr, w + 1, __ATOMIC_RELEASE);
    }
    int out_y = scan_y - 8, out_x = (cclk - GTIA_PIPE - 34) * 2;  /* GTIA sends the clock before */
    if (out_y < 0 || out_y >= GTIA_SCREEN_H || out_x < 0 || out_x + 1 >= GTIA_SCREEN_W) return;
    uint32_t *row = a->screen + out_y * GTIA_SCREEN_W + out_x;
    row[0] = (a->pal ? gtia_pal_palette_tbl : gtia_ntsc_palette_tbl)[c0];
    row[1] = (a->pal ? gtia_pal_palette_tbl : gtia_ntsc_palette_tbl)[c1];
}

static void fast_audio(atari800_t *a) {
    if (a->xl) {
        float xp = (float)pokey_audio_level(&a->pokey) * (0.55f / 60.0f);
        float xc = ((a->gtia.consol_out >> 3) & 1) ? 0.18f : 0.0f;
        push_audio_sample(a, xl_audio_mix(a, xp, xc));
        return;
    }
    float sample = (float)pokey_audio_level(&a->pokey) * (0.55f / 60.0f);
    if ((a->gtia.consol_out >> 3) & 1) sample += 0.18f;
    push_audio_sample(a, sample);
}

static void run_fast(atari800_t *a, int cycles) {
    antic_t *an = &a->antic;
    for (int cyc = 0; cyc < cycles; cyc++) {
        /* 6502: one tick if it had a clock last cycle (no DMA steal), same pin rules as step_cpu_core. */
        a->cpu_ticked = false;
        if (a->fast_cpu_clock) {
            uint64_t pins = a->cpu_pins & ~(M6502_IRQ | M6502_NMI | M6502_RDY);
            if (a->fast_pokey_irq || pia6520_irqa(&a->pia) || pia6520_irqb(&a->pia))
                pins |= M6502_IRQ;
            if (an->nmi_pulse) pins |= M6502_NMI;
            if (a->fast_rdy) pins |= M6502_RDY;     /* the read of last cycle is held */
            if (a->xex_active && !a->pending_jump && (pins & M6502_SYNC) &&
                M6502_GET_ADDR(pins) == (uint16_t)(a->xex_base + XEX_TRAP))
                xex_stage_next(a);
            if (a->pending_jump && (pins & M6502_SYNC)) {
                a->pending_jump = false;
                a->cpu.PC = a->jump_addr;
                M6502_SET_ADDR(pins, a->jump_addr);
                M6502_SET_DATA(pins, a->xs_any ? xs_fast_access(a, a->jump_addr, false, 0, false, false)
                                               : fast_mem(a, a->jump_addr, false));
            }
            a->cpu_pins = m6502_tick(&a->cpu, pins);
            a->cpu_ticked = true;
            if (a->cpu_pins & M6502_SYNC) {
                a->op_pc = M6502_GET_ADDR(a->cpu_pins);
                a->pc_hist[a->pc_hist_pos++ & 15] = a->op_pc;
                a->instr_count++;
            }
        }
        a->antic.out_en = false;
        a->pia.out_en = false;

        antic_begin_cycle(an, !a->console_sw[CON_SW_RESET], 1);
        bool dma = an->halt_active;
        /* the trace shows an opcode fetch on the cycle it reaches the bus (not one ANTIC took) */
        if (!dma && (a->cpu_pins & M6502_SYNC)) cpu_trace_op(a);
        uint16_t addr = M6502_GET_ADDR(a->cpu_pins);
        bool cpu_rd = !dma && (a->cpu_pins & M6502_RW);
        bool cpu_wr = !dma && !(a->cpu_pins & M6502_RW);
        /* 130XE with its memory in the sockets: every cycle is made on their pins */
        int xs_val = -1;
        if (a->xs_any)
            xs_val = xs_fast_access(a, dma ? an->dma_addr : addr, cpu_wr, M6502_GET_DATA(a->cpu_pins),
                                    dma && !an->ref_active, an->ref_active);

        /* PHI1: first color clock */
        uint16_t cols0 = gtia_cycle(&a->gtia, an->an_phi1, an->scan_y, an->cycle_x * 2);
        fast_video(a, cols0, an->scan_y, an->cycle_x * 2);

        /* PHI2: CPU reads from ANTIC, PIA and memory are decoded here */
        int cb2 = pia6520_cb2_out(&a->pia), ca2 = pia6520_ca2_out(&a->pia);
        /* CA1 is SIO PROCEED, as the cable delivered it last cycle (open collector, pulled up). */
        pia6520_edges(&a->pia, a->fast_sio_host[SIO_PROCEED], ca2 < 0 ? 1 : ca2, 1, cb2 < 0 ? 1 : cb2);
        int rd_val = -1;
        /* in socket mode the board's IO chips answer only where the MMU position's /IO says */
        bool io_ok = !a->xs_any || (a->xs_sel_now & XL_SEL_IO);
        if (cpu_rd && !io_ok) rd_val = xs_val;
        else if (cpu_rd) {
            switch (addr & 0xFF00u) {
            case 0xD400: rd_val = antic_read(an, (uint8_t)addr); break;
            case 0xD300: rd_val = pia6520_read(&a->pia, pia_rs(addr), fast_pia_pa(a), fast_pia_pb(a)); break;
            case 0xD200: rd_val = pokey_read(&a->pokey, (uint8_t)(addr & 0x0F)); break;
            case 0xD000: break;   /* GTIA is read after its second color clock */
            case 0xD500: { int v = slot_cctl(a, addr, -1); rd_val = v < 0 ? 0xFF : v; break; }
            default:     rd_val = a->xs_any ? xs_val : fast_mem(a, addr, false); break;
            }
        }

        /* second color clock */
        uint16_t cols1 = gtia_cycle(&a->gtia, an->an_phi2, an->scan_y, an->cycle_x * 2 + 1);
        if (a->gtia.gractl & 0x04) {
            uint8_t trig = fast_trig_pins(a);
            for (int t = 0; t < 4; t++)
                if (!((trig >> t) & 1)) a->gtia.trig_latch[t] = 0;
        }
        if (cpu_rd && io_ok && (addr & 0xFF00u) == 0xD000u)
            rd_val = gtia_read(&a->gtia, (uint8_t)(addr & 0x1F), fast_trig_pins(a), fast_consol_pins(a));
        fast_video(a, cols1, an->scan_y, an->cycle_x * 2 + 1);

        /* POKEY's /IRQ pin settles before the end of PHI2, so the 6502 sees what POKEY's
         * writes and tick change here only a cycle later (as on the pin-level path). */
        a->fast_pokey_irq = pokey_irq_asserted(&a->pokey);

        /* end of PHI2: register and RAM writes, then POKEY's tick */
        if (cpu_wr && io_ok) {
            uint8_t d = M6502_GET_DATA(a->cpu_pins);
            switch (addr & 0xFF00u) {
            case 0xD400: antic_write(an, (uint8_t)addr, d); break;
            case 0xD000: gtia_write(&a->gtia, (uint8_t)(addr & 0x1F), d); break;
            case 0xD200: pokey_write(&a->pokey, (uint8_t)(addr & 0x0F), d); break;
            case 0xD300: pia6520_write(&a->pia, pia_rs(addr), d); break;
            case 0xD500: slot_cctl(a, addr, d); break;
            default:
                if (a->xs_any) {
                    /* written on the sockets' pins in this cycle */
                } else if (a->xl) {
                    if (!(fast_xl_sel(a, addr) & XL_SEL_CI)) *fast_ram(a, addr, false) = d;
                } else if (addr < 0xC000u) {
                    bool cart = addr >= 0xA000u ? a->f_rd5 : (addr >= 0x8000u && a->f_rd4);
                    if (!cart) a->fram[addr] = d;
                }
                break;
            }
        }
        uint8_t ks = a->pokey.kscan & 0x3F;
        int r = kscan_row[ks >> 3], c = kscan_col[ks & 7];
        int kr1 = !((a->kgrid[r] >> c) & 1);
        int kr2 = !((a->kmod_rows >> r) & 1);
        /* The SIO lines through the cables: the computer drives COMMAND (CB2), DATA OUT and
         * MOTOR (CA2); the devices answer on DATA IN and PROCEED, open collector. */
        uint8_t *host = a->fast_sio_host;
        cb2 = pia6520_cb2_out(&a->pia);
        memset(host, 1, SIO_PINS + 1);
        host[SIO_COMMAND] = (uint8_t)(cb2 < 0 ? 1 : cb2);
        host[SIO_DATA_OUT] = a->pokey.sod_level;
        /* Q7 (PNP) sources +5 V to MOTOR while CA2 pulls its base low; otherwise it is off. */
        host[SIO_MOTOR] = (uint8_t)(ca2 == 0);
        sio_port_fast_step(a, host);
        int sid = host[SIO_DATA_IN];
        pokey_phi2_tick(&a->pokey, kr1, kr2, sid);

        if (dma) antic_complete_dma(an, a->xs_any ? (uint8_t)xs_val : fast_mem(a, an->dma_addr, true));
        else if (an->virt_active)       /* a virtual playfield fetch takes in the CPU's bus byte */
            antic_complete_dma(an, cpu_wr ? M6502_GET_DATA(a->cpu_pins) : rd_val >= 0 ? (uint8_t)rd_val : 0xFF);
        if (cpu_rd && rd_val >= 0) M6502_SET_DATA(a->cpu_pins, (uint8_t)rd_val);
        /* GTIA's /HALT and data pins as PHI2 falls */
        gtia_bus_cycle(&a->gtia, dma, dma ? (a->xs_any ? (uint8_t)xs_val : fast_mem(a, an->dma_addr, true))
                                          : M6502_GET_DATA(a->cpu_pins));
        a->fast_cpu_clock = !dma;

        if (logic_recording(&a->la)) {
            la_bus_t b;
            b.addr = dma ? an->dma_addr : addr;
            b.data = dma ? (a->xs_any ? (uint8_t)xs_val : fast_mem(a, an->dma_addr, true)) : M6502_GET_DATA(a->cpu_pins);
            b.flags = (uint8_t)(((dma || cpu_rd) ? LB_READ : 0) | (dma ? LB_DMA : 0) |
                                /* a stalled fetch keeps its pins until the cycle it completes on */
                                ((!dma && (a->cpu_pins & M6502_SYNC)) ? LB_SYNC : 0) |
                                ((a->fast_pokey_irq || pia6520_irqa(&a->pia) || pia6520_irqb(&a->pia)) ? LB_IRQ : 0) |
                                (an->nmi_pulse ? LB_NMI : 0) | (an->scan_y >= 248 ? LB_VBL : 0) |
                                (an->wsync_halt ? LB_WSYNC : 0));
            int c2 = pia6520_cb2_out(&a->pia);
            logic_fast_t fs = {
                .sio_in = (uint8_t)sid, .sio_out = a->pokey.sod_level, .sio_cmd = (uint8_t)(c2 < 0 ? 1 : c2),
                .sio_proceed = a->fast_sio_host[SIO_PROCEED], .sio_motor = (uint8_t)(ca2 == 0),
                .pa = fast_pia_pa(a), .pb = fast_pia_pb(a),
            };
            logic_sample(a, b, &fs, true);
        }

        a->fast_rdy = an->wsync_halt;
        antic_end_cycle(an);
        a->sync_watchdog++;
        fast_audio(a);
        a->sim.cycle++;
    }
}

static void run_pin(atari800_t *a, int cycles);

static void run_mode(atari800_t *a, bool fast, int cycles) {
    if (fast) {
        if (!a->fast_active) fast_enter(a);
        fast_scan_keys(a);
        run_fast(a, cycles);
        a->fast_cycles += (uint64_t)cycles;
    } else {
        if (a->fast_active) fast_leave(a);
        run_pin(a, cycles);
        a->pin_cycles += (uint64_t)cycles;
    }
}

void atari800_run(atari800_t *a, int cycles) {
    ctrl_poll(a);
    if (a->xl) { if (!a->xe) xl_osc_update(a); xl_audio_update(a); }
    bool can_fast = a->fast_enabled && a->cpu_running && !a->cpu_in_reset && board_is_healthy(a) &&
                    !a->vb.fitted &&            /* the VBXE board only exists on the nets */
                    (!a->xl || (!a->console_sw[CON_SW_RESET] && a->xl_rc_hi)) &&
                    (!a->xe || fabs(a->xl_rc_v - 5.0) < 0.2);   /* 130XE: C200 recharged after a RESET press */
    a->fast_ok = can_fast;
    if (!can_fast || a->pin_slice <= 0) { run_mode(a, can_fast, cycles); return; }
    /* The first pin_slice cycles of every frame run at pin level, the rest fast. */
    const int frame = a->frame_cycles;
    int slice = a->pin_slice < frame ? a->pin_slice : frame;
    while (cycles > 0) {
        int phase = (int)(a->sim.cycle % (uint64_t)frame);
        bool fast = phase >= slice;
        int n = fast ? frame - phase : slice - phase;
        /* Change over only on a cycle the CPU owns. The two paths hold a stolen or waiting cycle in
         * different places (the 130XE's /HALT is pipelined a cycle ahead at pin level), so a change
         * in the middle of one loses it. */
        if (fast != a->fast_active && (a->antic.halt_active || a->antic.wsync_halt || a->halt_told)) {
            run_mode(a, a->fast_active, 1);
            cycles -= 1;
            continue;
        }
        if (n > cycles) n = cycles;
        run_mode(a, fast, n);
        cycles -= n;
    }
}

/* Whether the last run was allowed to use the fast path (the pin-level slice at the start of
 * each frame for the scope does not count as off). */
bool atari800_fast_active(const atari800_t *a) { return a->fast_ok; }

static void run_pin(atari800_t *a, int cycles) {
    if (a->xl) { xl_run_pin(a, cycles); return; }
    net_sim_t *s = &a->sim;

    for (int cyc = 0; cyc < cycles; cyc++) {
        sim_part_t *p_an  = &s->parts[a->p_antic];
        sim_part_t *p_gt  = &s->parts[a->p_gtia];
        sim_part_t *p_pk  = &s->parts[a->p_pokey];
        sim_part_t *p_pia = &s->parts[a->p_pia];
        sim_part_t *p_cpu = &s->parts[a->p_cpu];

        /* Advance 6502 by one cycle if it received a full PHI0 clock in the previous cycle */
        step_cpu_core(a);

        /* Release previous cycle's latched read outputs on ANTIC and PIA */
        if (a->antic.out_en) { a->antic.out_en = false; net_sim_mark_dirty(s, a->p_antic); }
        if (a->pia.out_en)   { a->pia.out_en   = false; net_sim_mark_dirty(s, a->p_pia); }

        /* ANTIC plans current cycle (DMA, Refresh, VBI/DLI/RNMI, AN0..2 symbols) */
        if (!p_an->dead && pin_in(s, p_an, 36)) {
            antic_begin_cycle(&a->antic, pin_in(s, p_an, 6), pin_in(s, p_an, 4));
            net_sim_mark_dirty(s, a->p_antic);
        }

        /* /HALT (pin 9) has been down or up since PHI2 of the last cycle (antic_announce_halt);
         * Z302 FF1 latches it on the rising edge of FPHI0 at step 0. */
        if (!p_an->dead && pin_in(s, p_an, 36) && a->halt_told != (uint8_t)a->antic.halt_active)
            a->halt_late++;

        /* ---- STEP 0: PHI1 first half (OSC=1, ANTIC_PHI0=0, AN_PHI1) ---- */
        if (!p_cpu->dead)
            ic_drive_bus_cached(s, p_cpu, cpu6502_data_pins, 8, 0, false, &a->cache_cpu_data);
        step_osc_half(a, 1, 0, a->antic.an_phi1);
        /* Wake ONLY the selected 16K RAM card's 74LS158 row/col muxes once the new
         * cycle's address A0..A15 is settled (unselected cards have /RAS=1 so their
         * 4116s never sample MA0..MA6), plus ONLY chip-selected or releasing ROMs. */
        for (int slot = 0; slot < 3; slot++) {
            int z501 = a->p_ram_z501[slot];
            if (z501 >= 0 && !s->parts[z501].dead && pin_in(s, &s->parts[z501], 12)) {
                net_sim_mark_dirty(s, a->p_ram_mux[slot][0]);
                net_sim_mark_dirty(s, a->p_ram_mux[slot][1]);
            }
        }
        int rom_parts[7] = {
            a->p_rom_f, a->p_rom_e, a->p_rom_math,
            a->p_lc_rom[0], a->p_lc_rom[1], a->p_lc_rom[2], a->p_lc_rom[3]
        };
        for (int ri = 0; ri < 7; ri++) {
            int rp = rom_parts[ri];
            if (rp < 0 || s->parts[rp].dead) continue;
            rom_chip_state_t *rst = s->parts[rp].state;
            if (!pin_in(s, &s->parts[rp], 20) || (rst && rst->out_cache != -1))
                net_sim_mark_dirty(s, rp);
        }
        net_sim_settle(s);
        /* GTIA samples AN0..AN2 from its physical pins 18..20 for color clock 2*cx. */
        uint16_t cols0 = 0;
        if (!p_gt->dead) {
            uint8_t an_in = (uint8_t)(pin_in(s, p_gt, 18) |
                                      (pin_in(s, p_gt, 19) << 1) |
                                      (pin_in(s, p_gt, 20) << 2));
            cols0 = gtia_cycle(&a->gtia, an_in, a->antic.scan_y, a->antic.cycle_x * 2);
            net_sim_mark_dirty(s, a->p_gtia);
            net_sim_settle(s);
        }
        render_physical_video_clock(a, cols0, a->antic.scan_y, a->antic.cycle_x * 2);
        sample_step(a);

        /* ---- STEP 1: PHI1 second half (OSC=0, ANTIC_PHI0=0, RASTIME -> /RAS falls.) ---- */
        step_osc_half(a, 0, 0, a->antic.an_phi1);
        sample_step(a);

        /* ---- STEP 2: PHI2 first half (OSC=1, ANTIC_PHI0=1, MUX->Col, /CAS falls.) ---- */
        step_osc_half(a, 1, 1, a->antic.an_phi2);

        /* Check if CPU is reading ANTIC ($D4xx via Z401 Y4. Wait: ANTIC on CPU card
         * decodes $D400-$D4FF internally from its own A0..A15, R/W, and PHI2 pins.
         * Verify Figure 2-12: ANTIC has NO /CS pin — ANTIC has all 16 address pins
         * A0..A15, R/W (pin 14), and PHI2 (pin 29), so ANTIC decodes `(addr & 0xFF00) == 0xD400`
         * directly on its pins.) */
        if (!p_an->dead && pin_in(s, p_an, 29) && pin_in(s, p_an, 14) && !a->antic.halt_active) {
            uint16_t bus_a = (uint16_t)ic_read_bus(s, p_an, antic_addr_pins, 16);
            if ((bus_a & 0xFF00u) == 0xD400u) {
                a->antic.out_en = true;
                a->antic.out_data = antic_read(&a->antic, (uint8_t)bus_a);
                net_sim_mark_dirty(s, a->p_antic);
            }
        }

        /* Check if CPU is reading PIA ($D3xx: /CS2 pin 23=0, CS0 pin 22=1, CS1 pin 24=1, R/W pin 21=1, ENABLE pin 25=1) */
        if (!p_pia->dead) {
            if (!pin_in(s, p_pia, 34)) {
                pia6520_reset(&a->pia);
                net_sim_mark_dirty(s, a->p_pia);
            } else {
                int ctl = pia_ctl_pins(&a->pia);
                pia6520_edges(&a->pia, pin_in(s, p_pia, 40), pin_in(s, p_pia, 39),
                              pin_in(s, p_pia, 18), pin_in(s, p_pia, 19));
                if (pia_ctl_pins(&a->pia) != ctl) net_sim_mark_dirty(s, a->p_pia);
                bool pia_sel = !pin_in(s, p_pia, 23) && pin_in(s, p_pia, 22) &&
                               pin_in(s, p_pia, 24) && pin_in(s, p_pia, 25);
                if (pia_sel && pin_in(s, p_pia, 21)) {
                    uint8_t rs = (uint8_t)ic_read_bus(s, p_pia, pia_rs_pins, 2);
                    uint8_t pa = (uint8_t)ic_read_bus(s, p_pia, pia_pa_pins, 8);
                    uint8_t pb = (uint8_t)ic_read_bus(s, p_pia, pia_pb_pins, 8);
                    a->pia.out_en = true;
                    a->pia.out_data = pia6520_read(&a->pia, rs, pa, pb);
                    net_sim_mark_dirty(s, a->p_pia);
                }
            }
        }
        net_sim_settle(s);

        /* GTIA samples AN0..AN2 for second color clock 2*cx + 1, and /HALT for this cycle */
        uint16_t cols1 = 0;
        bool gt_halt = false;
        if (!p_gt->dead) {
            gt_halt = !pin_in(s, p_gt, 26);
            uint8_t an_in = (uint8_t)(pin_in(s, p_gt, 18) |
                                      (pin_in(s, p_gt, 19) << 1) |
                                      (pin_in(s, p_gt, 20) << 2));
            cols1 = gtia_cycle(&a->gtia, an_in, a->antic.scan_y, a->antic.cycle_x * 2 + 1);
            /* Update GTIA trigger latches if GRACTL bit 2 is set */
            if (a->gtia.gractl & 0x04) {
                for (int t = 0; t < 4; t++)
                    if (!pin_in(s, p_gt, 8 + t)) a->gtia.trig_latch[t] = 0;
            }
            net_sim_mark_dirty(s, a->p_gtia);
            net_sim_settle(s);
        }
        render_physical_video_clock(a, cols1, a->antic.scan_y, a->antic.cycle_x * 2 + 1);
        sample_step(a);

        /* ---- STEP 3: PHI2 second half (OSC=0, /WRITIME -> DRAM late write, bus latch.) ---- */
        /* /HALT for the next cycle changes in the second half of PHI2, after the color clock's
         * rising edge in the middle of the cycle. */
        antic_announce_halt(a, p_an);
        step_osc_half(a, 0, 1, a->antic.an_phi2);

        /* Commit LSI register WRITES at end of PHI2 (while PHI2 is still high.) */
        if (!p_an->dead && pin_in(s, p_an, 29) && !pin_in(s, p_an, 14)) {
            uint16_t bus_a = (uint16_t)ic_read_bus(s, p_an, antic_addr_pins, 16);
            if ((bus_a & 0xFF00u) == 0xD400u) {
                uint8_t d = (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8);
                antic_write(&a->antic, (uint8_t)bus_a, d);
                net_sim_mark_dirty(s, a->p_antic);
            }
        }
        if (!p_gt->dead && !pin_in(s, p_gt, 32) && !pin_in(s, p_gt, 33) && pin_in(s, p_gt, 30)) {
            uint8_t ga = (uint8_t)ic_read_bus(s, p_gt, gtia_addr_pins, 5);
            uint8_t gd = (uint8_t)ic_read_bus(s, p_gt, gtia_data_pins, 8);
            gtia_write(&a->gtia, ga, gd);
            net_sim_mark_dirty(s, a->p_gtia);
        }
        if (!p_pk->dead && pin_in(s, p_pk, 7)) {
            if (!pin_in(s, p_pk, 30) && pin_in(s, p_pk, 31) && !pin_in(s, p_pk, 32)) {
                uint8_t ka = (uint8_t)ic_read_bus(s, p_pk, pokey_addr_pins, 4);
                uint8_t kd = (uint8_t)ic_read_bus(s, p_pk, pokey_data_pins, 8);
                pokey_write(&a->pokey, ka, kd);
            }
            pokey_phi2_tick(&a->pokey, pin_in(s, p_pk, 25), pin_in(s, p_pk, 16), pin_in(s, p_pk, 24));
            net_sim_mark_dirty(s, a->p_pokey);
        }
        if (!p_pia->dead && pin_in(s, p_pia, 34)) {
            bool pia_sel = !pin_in(s, p_pia, 23) && pin_in(s, p_pia, 22) &&
                           pin_in(s, p_pia, 24) && pin_in(s, p_pia, 25);
            if (pia_sel && !pin_in(s, p_pia, 21)) {
                uint8_t rs = (uint8_t)ic_read_bus(s, p_pia, pia_rs_pins, 2);
                uint8_t pd = (uint8_t)ic_read_bus(s, p_pia, pia_data_pins, 8);
                pia6520_write(&a->pia, rs, pd);
                net_sim_mark_dirty(s, a->p_pia);
            }
        }


        /* The block cabled to the SIO jack runs this cycle on what the jack's pins show it. */
        sio_port_pin_step(a);

        /* Latch physical data bus D0..D7 into ANTIC (on a DMA or virtual DMA cycle) or 6502 (on
         * a CPU read cycle). */
        if (!p_an->dead && (a->antic.halt_active || a->antic.virt_active)) {
            uint8_t dma_d = (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8);
            antic_complete_dma(&a->antic, dma_d);
        }
        if (!p_gt->dead) gtia_bus_cycle(&a->gtia, gt_halt, (uint8_t)ic_read_bus(s, p_gt, gtia_data_pins, 8));
        if (!p_cpu->dead && pin_in(s, p_cpu, 37) && (a->cpu_pins & M6502_RW)) {
            uint8_t cpu_d = (uint8_t)ic_read_bus(s, p_cpu, cpu6502_data_pins, 8);
            M6502_SET_DATA(a->cpu_pins, cpu_d);
        }

        sample_step(a);

        if (logic_recording(&a->la)) {
            la_bus_t b;
            b.addr = (uint16_t)ic_read_bus(s, p_an, antic_addr_pins, 16);
            b.data = (uint8_t)ic_read_bus(s, p_an, antic_data_pins, 8);
            /* while ANTIC has the bus the 6502's SYNC and R/W pins still show its stalled cycle */
            bool dma = a->antic.halt_active;
            b.flags = (uint8_t)((dma ? LB_READ | LB_DMA : (pin_in(s, p_cpu, 34) ? LB_READ : 0) |
                                                         (pin_in(s, p_cpu, 7) ? LB_SYNC : 0)) |
                                (!pin_in(s, p_cpu, 4) ? LB_IRQ : 0) | (!pin_in(s, p_cpu, 6) ? LB_NMI : 0) |
                                (a->antic.scan_y >= 248 ? LB_VBL : 0) | (a->antic.wsync_halt ? LB_WSYNC : 0));
            logic_fast_t fs = { 0 };
            logic_sample(a, b, &fs, false);
        }

        antic_trace_cycle(a);
        if (!p_an->dead && pin_in(s, p_an, 36) && antic_end_cycle(&a->antic))
            antic_trace_frame_end();
        a->sync_watchdog++;
        sample_audio_cycle(a);
        s->cycle++;
    }
}

/* ------------------------------------------------------------------------ */
/* Board Creation, Wiring & Net Joins                                        */
/* ------------------------------------------------------------------------ */

static int atari_rail_of(const char *net) {
    if (!strcmp(net, "GND")) return RAIL_GND;
    /* Only the raw 9V AC transformer input at J206 is a permanent external source.
     * +5V (A202 7805), +12V (A201 78M12), and -5V (CR201) are generated dynamically
     * through S202 (Power Switch) & S201 (Cover Interlock Switch) on the Power Board. */
    if (!strcmp(net, "9VAC_IN") || !strcmp(net, "PWR$9VAC_IN")) return RAIL_VCC;
    return RAIL_NONE;
}

static int atari_kind_of(const char *ref) {
    const char *base = strchr(ref, '_');
    /* Distinguish S1_Z501 / S2_R501 sub-card prefixes from R_PA0 / R_TR0 pull-ups. */
    const char *r = (ref[0] == 'S' && isdigit((unsigned char)ref[1]) && ref[2] == '_')
                    ? (base + 1) : ref;
    if (!strncmp(ref, "LC_U", 4)) return PART_IC;
    if (!strcmp(ref, "LC_RD5") || !strcmp(ref, "LC_RD4")) return PART_LINK;
    if (!strcmp(r, "CR201") || !strcmp(r, "Q102")) return PART_IC;    /* 3-pin -5V reg & video mixer */
    if (!strcmp(r, "S201") || !strcmp(r, "S202") || !strcmp(r, "S203")) return PART_LINK;
    if (r[0] == 'A' || r[0] == 'Z') return PART_IC;
    if (r[0] == 'J') return PART_CONNECTOR;
    if (r[0] == 'L') return PART_LINK;
    if (r[0] == 'R') return PART_RESISTOR;
    return PART_OTHER;
}

/* Two-pin links (ferrite beads, 1-ohm sense links, power switch S202, cover interlock S201,
 * RF channel switch S203, and rectifier/inductor links) merged via union-find when intact. */
static const char *const link_parts[] = {
    "L301", "L302", "R312", "R313", "R404", "L111",
    "S202", "S201", "S203", "CR206", "L201", "R201", "L103", "L104", "L105",
    "LC_RD5", "LC_RD4"
};
#define N_LINK_PARTS ((int)(sizeof(link_parts) / sizeof(link_parts[0])))

/* The cartridge is a block of its own now (blocks/cart), plugged into J109 through the slot's
 * port. The cartridge board that used to be drawn into this one stays out of it. */
static void reset_left_cart_sockets(atari800_t *a) {
    net_sim_t *s = &a->sim;
    for (int i = 0; i < 4; i++)
        if (a->p_lc_rom[i] >= 0) s->parts[a->p_lc_rom[i]].removed = true;
    if (a->p_lc_rd5 >= 0)  s->parts[a->p_lc_rd5].removed  = true;
    if (a->p_lc_rd4 >= 0)  s->parts[a->p_lc_rd4].removed  = true;
    if (a->p_lc_edge >= 0) s->parts[a->p_lc_edge].removed = true;
}


void atari800_rebuild(atari800_t *a) {
    net_sim_t *s = &a->sim;
    /* the custom-EMMU 130XE has no U35: not a fault, so clearing faults does not fit one */
    if (a->xe && a->xe_custom_emmu && a->p_xe_u35 >= 0) s->parts[a->p_xe_u35].removed = true;
    if (a->nxs) xs_update(a);           /* XL and 130XE sockets: what each position holds now */

    net_sim_join_begin(s);
    if (a->xl) {
        xl_rebuild_joins(a);
        goto reset_caches;
    }
    reset_left_cart_sockets(a);

    /* 0. Card-edge gold fingers <-> Motherboard edge-connector slots:
     *    Every signal and power rail on a plug-in card (CPU, 10K OS ROM, 3x 16K RAM,
     *    and Left Cartridge) crosses its physical gold finger into the mating slot.
     *    Lifting/oxidizing ANY finger on a card OR any pin on a motherboard slot
     *    genuinely isolates that pin between the card and the backplane. */
    static const struct { const char *edge_ref, *slot_ref; } card_slots[] = {
        { "J301",    "J101" },
        { "J401",    "J107" },
        { "S1_J501", "J104" },
        { "S2_J501", "J103" },
        { "S3_J501", "J102" },
        { "J_LCART", "J109" },
    };
    for (size_t cs = 0; cs < sizeof(card_slots) / sizeof(card_slots[0]); cs++) {
        int pe = net_sim_find_part(s, card_slots[cs].edge_ref);
        int ps = net_sim_find_part(s, card_slots[cs].slot_ref);
        if (pe < 0 || ps < 0 || s->parts[pe].removed) continue;
        const sim_part_t *ep = &s->parts[pe];
        for (int k = 0; k < ep->npins; k++) {
            int epi = ep->first_pin + k;
            if (s->pins[epi].fault == PF_OPEN) continue;
            const char *pad = s->bd->pads[epi].name;
            int spi = atari800_pad_pin(a, ps, pad);
            if (spi < 0 || s->pins[spi].fault == PF_OPEN) continue;
            net_sim_join(s, s->pins[epi].net, s->pins[spi].net);
        }
    }

    /* 0b. Inter-board ribbon harnesses between Power Board CA014804 and Motherboard CA014829:
     *     J201 (22-pin Power Board umbilical) <-> J115 (22-pin Motherboard header)
     *     J202 (4-pin Console Switch header)  <-> J114 (Console Switch header)
     *     Lifting any pin on J115, J201, J114, or J202 genuinely breaks that wire. */
    static const struct { const char *ha, *hb; } harnesses[] = {
        { "J201", "J115" },
        { "J202", "J114" },
    };
    for (size_t hi = 0; hi < sizeof(harnesses) / sizeof(harnesses[0]); hi++) {
        int pa = net_sim_find_part(s, harnesses[hi].ha);
        int pb = net_sim_find_part(s, harnesses[hi].hb);
        if (pa < 0 || pb < 0 || s->parts[pa].removed || s->parts[pb].removed) continue;
        const sim_part_t *ap = &s->parts[pa];
        for (int k = 0; k < ap->npins; k++) {
            int api = ap->first_pin + k;
            if (s->pins[api].fault == PF_OPEN) continue;
            int bpi = atari800_pad_pin(a, pb, s->bd->pads[api].name);
            if (bpi < 0 || s->pins[bpi].fault == PF_OPEN) continue;
            net_sim_join(s, s->pins[api].net, s->pins[bpi].net);
        }
    }

    sio_jack_joins(a);

    /* 1. Ferrite beads, switches, cartridge RD5/RD4 jumpers, and 1-ohm links */
    for (int i = 0; i < N_LINK_PARTS; i++) {
        int pi = net_sim_find_part(s, link_parts[i]);
        if (pi < 0 || s->parts[pi].removed || s->parts[pi].rfault == RF_OPEN) continue;
        int p0 = s->parts[pi].first_pin;
        net_sim_join(s, s->pins[p0].net, s->pins[p0 + 1].net);
    }
    /* Shorted resistors become direct links */
    for (int i = 0; i < s->nparts; i++) {
        const sim_part_t *p = &s->parts[i];
        if (p->kind == PART_RESISTOR && p->rfault == RF_SHORT && p->npins == 2)
            net_sim_join(s, s->pins[p->first_pin].net, s->pins[p->first_pin + 1].net);
    }

    /* 2. Pressed Atari keyboard switches (join row net and col//KR2 net on J106.) */
    for (int k = 1; k < AKEY_COUNT; k++) {
        if (!a->keys[k]) continue;
        int r = key_matrix[k][0], c = key_matrix[k][1];
        int nr = a->net_kbr[r];
        int nc = (c == 8) ? a->net_kr2 : a->net_kbc[c];
        net_sim_join(s, nr, nc);
    }

    /* 3. Pressed Console switches (S204..S207 on Power Board / J114.) */
    static const char *const sw_refs[CON_SW_COUNT] = { "S204", "S207", "S206", "S205" };
    for (int sw = 0; sw < CON_SW_COUNT; sw++) {
        int spi = net_sim_find_part(s, sw_refs[sw]);
        bool shorted = spi >= 0 && s->parts[spi].rfault == RF_SHORT;
        bool open_sw = spi >= 0 && s->parts[spi].rfault == RF_OPEN;
        if (((a->console_sw[sw] && !open_sw) || shorted) && spi >= 0) {
            int p0 = s->parts[spi].first_pin;
            net_sim_join(s, s->pins[p0].net, s->pins[p0 + 1].net);
        }
    }

    /* 4. Joystick switches. A stick closes a contact between its connector's pin (1-4 directions,
     *    6 trigger) and pin 8 (GND) on J110-J113, so a lifted pin on either side breaks it. */
    static const char *const joy_refs[4] = { "J110", "J111", "J112", "J113" };
    for (int p = 0; p < 4; p++) {
        if (!a->joy[p]) continue;
        int jp = net_sim_find_part(s, joy_refs[p]);
        if (jp < 0 || s->parts[jp].npins < 9) continue;
        int p0 = s->parts[jp].first_pin;
        if (s->pins[p0 + 7].fault == PF_OPEN) continue;            /* pin 8, the stick's ground */
        for (int c = 0; c < 5; c++) {
            if (!(a->joy[p] & (1u << c))) continue;
            int pin = c < 4 ? c : 5;                               /* pins 1-4, or 6 for fire */
            if (s->pins[p0 + pin].fault == PF_OPEN) continue;
            net_sim_join(s, s->pins[p0 + pin].net, s->pins[p0 + 7].net);
        }
    }

    /* Reset bus drive caches so rebuilt nets get fresh drives */
reset_caches:
    for (int i = 0; i < s->nparts; i++) {
        sim_part_t *p = &s->parts[i];
        if (!p->state) continue;
        if (p->eval == IC_74LS243.eval)
            ((uint8_t *)p->state)[0] = 1;
        else if (p->eval == IC_74LS244.eval) {
            ((int32_t *)p->state)[0] = 0;
            ((int32_t *)p->state)[1] = 0;
        } else if (p->eval == IC_74LS158.eval) {
            ((int32_t *)p->state)[0] = 0;
        } else if (p->eval == IC_ROM_4K_HI.eval || p->eval == IC_ROM_4K_LO.eval ||
                   p->eval == IC_ROM_2K_HI.eval || p->eval == IC_ROM_16K.eval ||
                   p->eval == IC_ROM_8K.eval) {
            ((rom_chip_state_t *)p->state)->out_cache = 0;
        }
    }
    a->cache_cpu_addr = a->cache_cpu_data = 0;
    a->cache_antic_addr = a->cache_antic_data = 0;
    a->cache_gtia_data = a->cache_pokey_data = a->cache_pia_data = 0;
    a->cache_gtia_lum = a->cache_gtia_csync = a->cache_gtia_consol = a->cache_gtia_col = -1;
    a->gtia_trig_pu = false;

    /* Pass 1: evaluate the 3 voltage regulators (A202 +5V, A201 +12V, CR201 -5V) first
     * so +5V, +12V, and -5V settle to their true regulated states before checking IC power. */
    int regs[3] = { a->p_a202, a->p_a201, a->p_cr201 };
    for (int r = 0; r < 3; r++)
        if (regs[r] >= 0) net_sim_update_part_power(s, regs[r]);
    net_sim_rebuild(s);
    net_sim_settle(s);

    /* Pass 2: update every IC's power state against the live +5V, +12V, and -5V rails,
     * and if any IC changed power state, rebuild & settle cleanly. */
    bool pwr_changed = false;
    for (int i = 0; i < s->nparts; i++) {
        uint8_t prev_pwr = s->parts[i].power;
        bool prev_dead = s->parts[i].dead;
        net_sim_update_part_power(s, i);
        if (s->parts[i].power != prev_pwr || s->parts[i].dead != prev_dead)
            pwr_changed = true;
    }
    if (pwr_changed) {
        net_sim_rebuild(s);
        net_sim_settle(s);
    }
    if (a->sio_port) sio_jack_parts_read(&a->sio_parts, s, a->p_sio_jack);   /* what a cable in the jack meets */
}

static void setup_connector_funcs(atari800_t *a) {
    net_sim_t *s = &a->sim;
    a->pin_func = calloc((size_t)s->npins, sizeof(char *));
    int nconns;
    const conn_meta_t *conns = conn_table(a, &nconns);
    a->conn_strings = calloc((size_t)nconns, sizeof(char *));
    for (int i = 0; i < nconns; i++) {
        const conn_meta_t *cm = &conns[i];
        int part = net_sim_find_part(s, cm->ref);
        if (part < 0) continue;
        char *copy = strdup(cm->pins), *save = NULL;
        a->conn_strings[i] = copy;
        for (char *tok = strtok_r(copy, " ", &save); tok; tok = strtok_r(NULL, " ", &save)) {
            char *eq = strchr(tok, '=');
            if (!eq) continue;
            *eq++ = 0;
            for (char *c = eq; *c; c++) if (*c == '_') *c = ' ';
            int pin = atari800_pad_pin(a, part, tok);
            if (pin >= 0) a->pin_func[pin] = eq;
        }
    }
    /* Copy pin function labels onto card-edge gold fingers from their mating motherboard slots */
    static const struct { const char *edge_ref, *slot_ref; } edge_map[] = {
        { "J301", "J101" }, { "J401", "J107" },
        { "S1_J501", "J104" }, { "S2_J501", "J103" }, { "S3_J501", "J102" },
        { "J_LCART", "J109" },
    };
    for (size_t cs = 0; cs < sizeof(edge_map) / sizeof(edge_map[0]); cs++) {
        int pe = net_sim_find_part(s, edge_map[cs].edge_ref);
        int ps = net_sim_find_part(s, edge_map[cs].slot_ref);
        if (pe < 0 || ps < 0) continue;
        const sim_part_t *ep = &s->parts[pe];
        for (int k = 0; k < ep->npins; k++) {
            int epi = ep->first_pin + k;
            int spi = atari800_pad_pin(a, ps, s->bd->pads[epi].name);
            if (spi >= 0 && a->pin_func[spi]) a->pin_func[epi] = a->pin_func[spi];
        }
    }
}

static void setup_passives(atari800_t *a) {
    net_sim_t *s = &a->sim;
    for (int i = 0; i < s->nparts; i++) {
        sim_part_t *p = &s->parts[i];
        if (p->kind != PART_RESISTOR || p->npins != 2) continue;
        /* Skip 1-ohm links handled in link_parts[] */
        bool is_link = false;
        for (int k = 0; k < N_LINK_PARTS; k++)
            if (!strcmp(p->ref, link_parts[k])) is_link = true;
        if (is_link) continue;

        int p1 = p->first_pin, p2 = p->first_pin + 1;
        int n1 = s->pins[p1].net, n2 = s->pins[p2].net;
        const char *nm1 = n1 >= 0 ? s->nets[n1].name : "";
        const char *nm2 = n2 >= 0 ? s->nets[n2].name : "";
        const char *bn1 = strchr(nm1, '$') ? strchr(nm1, '$') + 1 : nm1;
        const char *bn2 = strchr(nm2, '$') ? strchr(nm2, '$') + 1 : nm2;
        bool vcc1 = (n1 >= 0 && s->nets[n1].rail == RAIL_VCC) || !strcmp(bn1, "+5V") || !strcmp(bn1, "+12V");
        bool vcc2 = (n2 >= 0 && s->nets[n2].rail == RAIL_VCC) || !strcmp(bn2, "+5V") || !strcmp(bn2, "+12V");
        bool gnd1 = (n1 >= 0 && s->nets[n1].rail == RAIL_GND) || !strcmp(bn1, "GND");
        bool gnd2 = (n2 >= 0 && s->nets[n2].rail == RAIL_GND) || !strcmp(bn2, "GND");
        if (!strcmp(p->ref, "R403") || strstr(p->ref, "R501")) {
            passive_configure(s, i, PASSIVE_DELAY, p1, p2);
        } else if (!strcmp(p->ref, "R155")) {
            passive_configure(s, i, PASSIVE_POR, p2, p1);
        } else if (vcc1) {
            passive_configure(s, i, PASSIVE_PULLUP, p2, p1);
        } else if (vcc2) {
            passive_configure(s, i, PASSIVE_PULLUP, p1, p2);
        } else if (gnd1) {
            passive_configure(s, i, PASSIVE_PULLDOWN, p2, p1);
        } else if (gnd2) {
            passive_configure(s, i, PASSIVE_PULLDOWN, p1, p2);
        }
    }
    /* Crystal X101: pin 2 drives OSC */
    a->p_x101 = net_sim_find_part(s, "X101");
    if (a->p_x101 >= 0)
        s->pins[s->parts[a->p_x101].first_pin + 1].flags = PIN_OUT;
}

atari800_t *atari800_create(bool with_basic) {
    atari800_t *a = calloc(1, sizeof(*a));
    a->screen = calloc(GTIA_SCREEN_W * GTIA_SCREEN_H, sizeof(uint32_t));
    a->vtap = calloc(VTAP_SIZE, sizeof(uint32_t));
    a->fast_enabled = true;
    a->pin_slice = 0;
    a->scope_pin = -1;

    net_sim_desc_t desc = {
        .rail_of = atari_rail_of,
        .kind_of = atari_kind_of,
        .cycles_per_us = ATARI_CPU_HZ / 1e6,
    };
    net_sim_init(&a->sim, bench_load(a, &bd_atari800), &desc);
    net_sim_t *s = &a->sim;

    for (int i = 0; i < s->nparts; i++) s->parts[i].user = a;

    a->st_hi    = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->st_lo    = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->st_float = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->st_fight = calloc((size_t)s->nnets, sizeof(uint32_t));
    a->pst_hi   = calloc((size_t)s->npins, sizeof(uint32_t));
    a->pst_lo   = calloc((size_t)s->npins, sizeof(uint32_t));
    a->pst_off  = calloc((size_t)s->npins, sizeof(uint32_t));
    a->pst_weak = calloc((size_t)s->npins, sizeof(uint32_t));

    /* Bind all IC part models */
    for (int i = 0; i < N_BOARD_PARTS; i++) {
        int idx = net_sim_find_part(s, board_parts[i].ref);
        if (idx >= 0 && board_parts[i].type) ic_bind_type(s, idx, board_parts[i].type);
    }

    a->p_cpu      = net_sim_find_part(s, "A303");
    a->p_antic    = net_sim_find_part(s, "A302");
    a->p_gtia     = net_sim_find_part(s, "A301");
    a->p_pokey    = net_sim_find_part(s, "A101");
    a->p_pia      = net_sim_find_part(s, "A102");
    a->p_rom_f    = net_sim_find_part(s, "A401");
    a->p_rom_e    = net_sim_find_part(s, "A403");
    a->p_rom_math = net_sim_find_part(s, "A402");
    a->p_a103     = net_sim_find_part(s, "A103");
    a->p_a104     = net_sim_find_part(s, "A104");
    a->p_q102     = net_sim_find_part(s, "Q102");
    a->p_a201     = net_sim_find_part(s, "A201");
    a->p_a202     = net_sim_find_part(s, "A202");
    a->p_cr201    = net_sim_find_part(s, "CR201");
    a->p_a203     = net_sim_find_part(s, "A203");

    /* Attach the AltirraOS 800 10KB ROM slices to Personality Card sockets A402, A403, A401.
     * The chips read the board's own copy so the hex editor can patch it live. */
    memcpy(a->os_rom, rom_altirraos_800, sizeof(a->os_rom));
    /* A800HW_OS_ROM=file: a 10K operating system image for the three OS ROM sockets, in place
     * of the built-in one. It is only ever read from the file. */
    if (getenv("A800HW_OS_ROM")) {
        FILE *f = fopen(getenv("A800HW_OS_ROM"), "rb");
        uint8_t img[sizeof(a->os_rom) + 1];
        size_t n = f ? fread(img, 1, sizeof(img), f) : 0;
        if (f) fclose(f);
        if (n == sizeof(a->os_rom)) memcpy(a->os_rom, img, n);
        else fprintf(stderr, "A800HW_OS_ROM: %s is not a %zu byte image; using the built-in OS\n", getenv("A800HW_OS_ROM"), sizeof(a->os_rom));
    }
    ((rom_chip_state_t *)s->parts[a->p_rom_math].state)->data = a->os_rom + 0x0000;
    ((rom_chip_state_t *)s->parts[a->p_rom_e].state)->data    = a->os_rom + 0x0800;
    ((rom_chip_state_t *)s->parts[a->p_rom_f].state)->data    = a->os_rom + 0x1800;

    /* Cache 4116 DRAM chip & 74LS10/74LS158 indices */
    for (int slot = 0; slot < 3; slot++) {
        char ref[16];
        snprintf(ref, sizeof(ref), "S%d_Z501", slot + 1);
        a->p_ram_z501[slot] = net_sim_find_part(s, ref);
        snprintf(ref, sizeof(ref), "S%d_Z503", slot + 1);
        a->p_ram_mux[slot][0] = net_sim_find_part(s, ref);
        snprintf(ref, sizeof(ref), "S%d_Z504", slot + 1);
        a->p_ram_mux[slot][1] = net_sim_find_part(s, ref);
        for (int bit = 0; bit < 8; bit++) {
            snprintf(ref, sizeof(ref), "S%d_Z%d", slot + 1, 512 - bit);
            a->p_ram[slot][bit] = net_sim_find_part(s, ref);
        }
    }

    /* Cache physical video & audio output pins:
     *   A103 (CD4050 on Motherboard, Figure 2-6B):
     *     pin 10 = VID_LUM0, pin 15 = VID_LUM1, pin 12 = VID_LUM2, pin 4 = VID_LUM3, pin 6 = VID_SYNC
     *   A301 (GTIA on CPU Card):
     *     pin 21 = COL (NTSC chroma), pin 15 = CON_S3 (console speaker)
     *   A101 (POKEY on Motherboard):
     *     pin 37 = AUD (4-channel audio) */
    if (a->p_a103 >= 0) {
        a->pin_vid_lum[0] = part_pin(&s->parts[a->p_a103], 10);
        a->pin_vid_lum[1] = part_pin(&s->parts[a->p_a103], 15);
        a->pin_vid_lum[2] = part_pin(&s->parts[a->p_a103], 12);
        a->pin_vid_lum[3] = part_pin(&s->parts[a->p_a103], 4);
        a->pin_vid_sync   = part_pin(&s->parts[a->p_a103], 6);
    }
    a->pin_vid_comp = (a->p_q102 >= 0) ? part_pin(&s->parts[a->p_q102], 7) : -1;
    if (a->p_gtia >= 0) {
        a->pin_vid_col    = part_pin(&s->parts[a->p_gtia], 21);
        a->pin_consol_spk = part_pin(&s->parts[a->p_gtia], 15);
    }
    if (a->p_pokey >= 0)
        a->pin_pokey_aud  = part_pin(&s->parts[a->p_pokey], 37);

    int j105 = net_sim_find_part(s, "J105");
    if (j105 >= 0) {
        int pspk = atari800_pad_pin(a, j105, "2");
        if (pspk >= 0) a->pin_consol_spk = pspk;
    }

    int j203 = net_sim_find_part(s, "J203");
    a->pin_rf_out = atari800_pad_pin(a, j203, "1");

    int j205 = net_sim_find_part(s, "J205");
    a->pin_mon_lum = atari800_pad_pin(a, j205, "1");
    a->pin_mon_gnd = atari800_pad_pin(a, j205, "2");
    a->pin_mon_aud = atari800_pad_pin(a, j205, "3");
    a->pin_mon_vid = atari800_pad_pin(a, j205, "4");
    a->pin_mon_chr = atari800_pad_pin(a, j205, "5");

    /* Configure Left (J109, driven by physical Left Cartridge PCB LC_U1..U4.) and Right (J108) cartridge slots */
    a->p_left_cart  = net_sim_find_part(s, "J109");
    a->p_right_cart = net_sim_find_part(s, "J108");
    a->p_lc_rom[0]  = net_sim_find_part(s, "LC_U1");
    a->p_lc_rom[1]  = net_sim_find_part(s, "LC_U2");
    a->p_lc_rom[2]  = net_sim_find_part(s, "LC_U3");
    a->p_lc_rom[3]  = net_sim_find_part(s, "LC_U4");
    a->p_lc_rd5     = net_sim_find_part(s, "LC_RD5");
    a->p_lc_rd4     = net_sim_find_part(s, "LC_RD4");
    a->p_lc_edge    = net_sim_find_part(s, "J_LCART");
    sio_jack_bind(a, "J204");
    /* This board has /S5 on pad 15 of the left slot and /S4 on pad 12 as well as pad 1, and no
     * cartridge control line there at all, so that is taken from the right slot's pad; the
     * right slot answers $8000 only, with /S4 and RD4 where a left cartridge finds /S5 and RD5. */
    static const slot_rewire_t left[] = { { CARTP_S5, "15" }, { CARTP_CCTL, "J108.15" }, { 0, NULL } };
    static const slot_rewire_t right[] = { { CARTP_S4, "" }, { CARTP_CCTL, "" }, { CARTP_RD4, "" }, { 0, NULL } };
    slot_setup(a, a->p_left_cart, "LEFT CARTRIDGE", left, CARTP_S4, CARTP_S5, CARTP_RD4, CARTP_RD5);
    slot_setup(a, a->p_right_cart, "RIGHT CARTRIDGE", right, CARTP_S5, 0, CARTP_RD5, 0);
    sio_port_setup(a, a->p_sio_jack);
    video_ports_setup(a);
    (void)with_basic;       /* whoever sets up the bench pushes a cartridge in */
    reset_left_cart_sockets(a);

    setup_passives(a);
    setup_connector_funcs(a);

    /* Assign fast 64-bit bus bitmap bits:
     *   0..15  = backplane A0..A15
     *   16..23 = CPU/RAM D0..D7
     *   24..31 = Peripheral/ROM MD0..MD7
     *   32..52 = 3x 16K RAM card multiplexed address buses S1..3_MA0..MA6 (dram4116_addr order)
     *   53..60 = CPU Card Z303 74LS244 inputs CPU_MPU_A7..A0 (ls244_1a / ls244_2a order) */
    char bname[32];
    for (int i = 0; i < 16; i++) {
        snprintf(bname, sizeof(bname), "A%d", i);
        net_sim_set_bus_bit(s, net_sim_find_net(s, bname), i);
    }
    for (int i = 0; i < 8; i++) {
        snprintf(bname, sizeof(bname), "D%d", i);
        net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 16 + i);
        snprintf(bname, sizeof(bname), "MD%d", i);
        net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 24 + i);
    }
    for (int slot = 0; slot < 3; slot++) {
        for (int i = 0; i < 7; i++) {
            snprintf(bname, sizeof(bname), "S%d$S%d_MA%d", slot + 1, slot + 1, i);
            net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 32 + slot * 7 + i);
        }
    }
    for (int i = 0; i < 8; i++) {
        snprintf(bname, sizeof(bname), "CPU$CPU_MPU_A%d", 7 - i);
        net_sim_set_bus_bit(s, net_sim_find_net(s, bname), 53 + i);
    }

    /* Cache switch nets */
    a->net_gnd = net_sim_find_net(s, "GND");
    a->net_vcc = net_sim_find_net(s, "+5V");
    a->net_kr2 = net_sim_find_net(s, "/KR2");
    static const char *const kbr_names[8] = {
        "KBR_P14", "KBR_P1", "KBR_P2", "KBR_P15", "KBR_P4", "KBR_P13", "KBR_P12", "KBR_P5"
    };
    static const char *const kbc_names[8] = {
        "KBC_P1", "KBC_P2", "KBC_P15", "KBC_P4", "KBC_P5", "KBC_P14", "KBC_P13", "KBC_P12"
    };
    for (int i = 0; i < 8; i++) {
        a->net_kbr[i] = net_sim_find_net(s, kbr_names[i]);
        a->net_kbc[i] = net_sim_find_net(s, kbc_names[i]);
    }
    a->net_con[CON_SW_RESET]  = net_sim_find_net(s, "/RNMI");
    a->net_con[CON_SW_START]  = net_sim_find_net(s, "CON_S0");
    a->net_con[CON_SW_SELECT] = net_sim_find_net(s, "CON_S1");
    a->net_con[CON_SW_OPTION] = net_sim_find_net(s, "CON_S2");

    /* Default scope trace: CPU/ANTIC address bit A0 (ANTIC A302 pin 13) so the user
     * immediately sees a live, dynamically changing digital bus waveform on boot. */
    if (a->p_antic >= 0)
        a->scope_pin = part_pin(&s->parts[a->p_antic], 13);

    atari800_power_on(a);
    return a;
}

void atari800_destroy(atari800_t *a) {
    if (!a) return;
    logic_free(&a->la);
    for (int k = 0; k < a->blk.nports; k++) port_free(&a->ports[k]);
    net_sim_free(&a->sim);
    bench_free(a->bench_bd);
    free(a->screen);
    free(a->vtap);
    free(a->fram);
    free(a->xe_ext);
    free(a->st_hi); free(a->st_lo); free(a->st_float); free(a->st_fight);
    free(a->pst_hi); free(a->pst_lo); free(a->pst_off); free(a->pst_weak);
    int nconns;
    conn_table(a, &nconns);
    for (int i = 0; i < nconns; i++) free(a->conn_strings[i]);
    free(a->conn_strings);
    free(a->pin_func);
    free(a);
}

void atari800_power_on(atari800_t *a) {
    net_sim_t *s = &a->sim;
    a->fast_active = false;     /* a power cycle starts from the chips, not the fast RAM copy */
    s->cycle = 0;
    net_sim_seed(s, 1);
    net_sim_discharge(s);

    for (int i = 0; i < s->nparts; i++)
        if (s->parts[i].reset) s->parts[i].reset(s, &s->parts[i]);

    memset(&a->cpu, 0, sizeof(a->cpu));
    a->cpu_pins = m6502_init(&a->cpu, &(m6502_desc_t){0});
    a->cpu_in_reset = true;
    a->cpu_running = false;
    a->seen_phi0 = 0;
    a->xl_halted = false;
    a->xl_halt_latch = 1;
    a->halt_told = 0;
    a->xl_rc_v = 0;
    a->xl_rc_hi = 0;
    a->xl_osc_sig = 0;

    antic_init(&a->antic);
    gtia_init(&a->gtia);
    atari800_set_pal_fitted(a, a->pal);
    pokey_init(&a->pokey);
    pia6520_reset(&a->pia);

    memset(a->screen, 0, GTIA_SCREEN_W * GTIA_SCREEN_H * sizeof(uint32_t));
    memset(a->scope, 0, sizeof(a->scope));
    a->scope_pos = 0;
    a->seen_csync_lo = a->seen_csync_hi = false;
    a->seen_col_lo   = a->seen_col_hi   = false;
    a->sync_watchdog = 0;

    atari800_rebuild(a);
    net_sim_settle(s);
    atari800_stats_reset(a);
}

/* ------------------------------------------------------------------------ */
/* DRAM Backdoor Peek/Poke & Binary Load (.xex)                              */
/* ------------------------------------------------------------------------ */

/* Notice how the 16K RAM card's two 74LS158 INVERTING muxes map system address
 * bits into 4116 row/col cells.
 * Let's check `gen_atari800_board.py`:
 *   Row phase (MUX_SEL = 1 -> inverted B inputs):
 *     4116 A0(5)=/A6, A5(10)=/A5, A4(11)=/A4, A3(12)=/A3, A2(6)=/A1, A1(7)=/A0, A6(13)=/A2.
 *   Col phase (MUX_SEL = 0 -> inverted A inputs):
 *     4116 A0(5)=/A13, A5(10)=/A12, A4(11)=/A11, A3(12)=/A10, A2(6)=/A8, A1(7)=/A7, A6(13)=/A9.
 *   And `dram4116_addr[7] = { 5, 7, 6, 12, 11, 10, 13 }` (4116 pins A0, A1, A2, A3, A4, A5, A6).
 * Let's compute the exact 14-bit `cell = (row << 7) | col` for any 16-bit CPU `addr`. */
static int dram_cell_index(uint16_t addr) {
    unsigned inv = ~addr;
    unsigned row = ((inv >> 6) & 1u)        /* 4116 A0(5)  = /A6 */
                 | (((inv >> 0) & 1u) << 1) /* 4116 A1(7)  = /A0 */
                 | (((inv >> 1) & 1u) << 2) /* 4116 A2(6)  = /A1 */
                 | (((inv >> 3) & 1u) << 3) /* 4116 A3(12) = /A3 */
                 | (((inv >> 4) & 1u) << 4) /* 4116 A4(11) = /A4 */
                 | (((inv >> 5) & 1u) << 5) /* 4116 A5(10) = /A5 */
                 | (((inv >> 2) & 1u) << 6);/* 4116 A6(13) = /A2 */

    unsigned col = ((inv >> 13) & 1u)       /* 4116 A0(5)  = /A13 */
                 | (((inv >> 7)  & 1u) << 1)/* 4116 A1(7)  = /A7  */
                 | (((inv >> 8)  & 1u) << 2)/* 4116 A2(6)  = /A8  */
                 | (((inv >> 10) & 1u) << 3)/* 4116 A3(12) = /A10 */
                 | (((inv >> 11) & 1u) << 4)/* 4116 A4(11) = /A11 */
                 | (((inv >> 12) & 1u) << 5)/* 4116 A5(10) = /A12 */
                 | (((inv >> 9)  & 1u) << 6);/* 4116 A6(13) = /A9  */

    return (int)((row << 7) | col);
}

static uint8_t dram_peek_chips(const atari800_t *a, uint16_t addr) {
    if (addr >= 0xC000u) return 0xFF;
    int slot = addr >> 14;
    int cell = dram_cell_index(addr);
    uint8_t v = 0;
    for (int bit = 0; bit < 8; bit++) {
        int pi = a->p_ram[slot][bit];
        if (pi < 0) continue;
        const dram4116_state_t *st = a->sim.parts[pi].state;
        if (st && st->cells[cell]) v |= (uint8_t)(1u << bit);
    }
    return v;
}

static void dram_poke_chips(atari800_t *a, uint16_t addr, uint8_t val) {
    if (addr >= 0xC000u) return;
    int slot = addr >> 14;
    int cell = dram_cell_index(addr);
    for (int bit = 0; bit < 8; bit++) {
        int pi = a->p_ram[slot][bit];
        if (pi < 0) continue;
        dram4116_state_t *st = a->sim.parts[pi].state;
        if (st) st->cells[cell] = (val >> bit) & 1;
    }
}

/* RAM as the CPU sees it: the fast path's copy while it runs, otherwise the 4116 cells. */
uint8_t atari800_dram_peek(const atari800_t *a, uint16_t addr) {
    /* 130XE with its memory behind the sockets: the board holds none of it; a read cycle on the
     * sockets' pins fetches the byte. A pulled DRAM with nothing plugged in is not that: the RAM
     * is still the board's chips, less the pulled one. */
    if (a->xs_any && (a->fast_active || (!a->xs_board_ram && a->xs_mem_plug)))
        return xs_fast_access((atari800_t *)a, addr, false, 0, false, false);
    if (a->xl) return a->fast_active ? a->fram[addr] : xl_dram_peek(a, addr);
    if (a->fast_active && addr < 0xC000u) return a->fram[addr];
    return dram_peek_chips(a, addr);
}

void atari800_dram_poke(atari800_t *a, uint16_t addr, uint8_t val) {
    if (a->xs_any && (a->fast_active || (!a->xs_board_ram && a->xs_mem_plug))) { xs_fast_access(a, addr, true, val, false, false); return; }
    if (a->xl) { if (a->fast_active) a->fram[addr] = val; else xl_dram_poke(a, addr, val); return; }
    if (a->fast_active && addr < 0xC000u) { a->fram[addr] = val; return; }
    dram_poke_chips(a, addr, val);
}

static bool load_xex_into_dram(atari800_t *a, const char *path, bool run, char *msg, int msglen) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        snprintf(msg, (size_t)msglen, "cannot open %s", path);
        return false;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 6) {
        fclose(f);
        snprintf(msg, (size_t)msglen, "file too short for Atari .xex");
        return false;
    }
    uint8_t *buf = malloc((size_t)sz);
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf); fclose(f);
        snprintf(msg, (size_t)msglen, "read error on %s", path);
        return false;
    }
    fclose(f);

    if (buf[0] != 0xFF || buf[1] != 0xFF) {
        free(buf);
        snprintf(msg, (size_t)msglen, "invalid .xex header (missing $FFFF)");
        return false;
    }

    if (run) {
        /* Have the 6502 load the file itself, the way a DOS would: every byte
         * is written over the bus (so it lands wherever the address decodes to
         * at that moment), and a segment that sets INITAD ($02E2) has its
         * routine called before the next segment loads. */
        int segs = 0;
        uint16_t first = 0;
        bool used[256] = { false };
        size_t q = 2;
        while (q + 4 <= (size_t)sz) {
            uint16_t s = (uint16_t)(buf[q] | (buf[q + 1] << 8));
            if (s == 0xFFFFu) { q += 2; continue; }
            uint16_t e = (uint16_t)(buf[q + 2] | (buf[q + 3] << 8));
            q += 4;
            if (e < s || q + (size_t)(e - s + 1) > (size_t)sz) break;
            if (!segs) first = s;
            for (unsigned pg = s >> 8; pg <= (unsigned)(e >> 8); pg++) used[pg] = true;
            q += (size_t)(e - s + 1);
            segs++;
        }
        if (!segs) {
            free(buf);
            snprintf(msg, (size_t)msglen, "no valid segments in %s", path);
            return false;
        }
        /* The loader lives where a program is least likely to keep its own data while it loads:
         * the cassette buffer and the free pages after it. The bottom of the stack page comes
         * last: loaders of banked programs keep tables there between their INIT calls. */
        static const uint16_t homes[] = { 0x0400, 0x0500, 0x0600, 0x0700, 0x0100 };
        uint16_t base = 0;
        for (size_t i = 0; i < sizeof(homes) / sizeof(homes[0]); i++)
            if (!used[homes[i] >> 8]) { base = homes[i]; break; }
        if (!base) {
            free(buf);
            snprintf(msg, (size_t)msglen, "no free page for the loader in %s", path);
            return false;
        }
        const uint16_t trap = (uint16_t)(base + XEX_TRAP), thunk = (uint16_t)(base + 22);
        const uint16_t chunk = (uint16_t)(base + 0x30);
        const uint8_t stub[36] = {
            0xA0, 0x00,                                         /*  0 LDY #0        */
            0xB9, (uint8_t)chunk, (uint8_t)(chunk >> 8),        /*  2 LDA chunk,Y   */
            0x99, 0x00, 0x00,                                   /*  5 STA dest,Y    */
            0xC8,                                               /*  8 INY           */
            0xC0, 0x00,                                         /*  9 CPY #count    */
            0xD0, 0xF5,                                         /* 11 BNE 2         */
            0x4C, (uint8_t)trap, (uint8_t)(trap >> 8),          /* 13 JMP self      */
            0x20, (uint8_t)thunk, (uint8_t)(thunk >> 8),        /* 16 JSR thunk     */
            0x4C, (uint8_t)trap, (uint8_t)(trap >> 8),          /* 19 JMP 13        */
            0x6C, 0xE2, 0x02,                                   /* 22 JMP ($02E2)   */
            /* XL/XE entry: the loader first switches the BASIC and self-test ROMs out, as a
             * binary loader on these machines does, so the file lands in RAM. */
            0xAD, 0x01, 0xD3,                                   /* 25 LDA PORTB     */
            0x09, 0x82,                                         /* 28 ORA #$82      */
            0x8D, 0x01, 0xD3,                                   /* 30 STA PORTB     */
            0x4C, (uint8_t)trap, (uint8_t)(trap >> 8),          /* 33 JMP 13        */
        };
        for (unsigned i = 0; i < sizeof(stub); i++)
            atari800_dram_poke(a, (uint16_t)(base + i), stub[i]);
        free(a->xex_buf);
        a->xex_buf = buf;
        a->xex_len = (size_t)sz;
        a->xex_pos = 2;
        a->xex_base = base;
        a->xex_seg_open = a->xex_init = a->xex_have_run = false;
        a->xex_first = first;
        a->xex_have_first = true;
        a->xex_active = true;
        a->pending_jump = true;
        a->jump_addr = a->xl ? (uint16_t)(base + 25) : trap;
        snprintf(msg, (size_t)msglen, "Loading %d segment(s) through the CPU", segs);
        return true;
    }

    size_t pos = 2;
    uint16_t first_start = 0, run_addr = 0;
    bool have_run = false, have_first = false;
    int segs = 0;

    while (pos + 4 <= (size_t)sz) {
        uint16_t s = (uint16_t)buf[pos] | ((uint16_t)buf[pos + 1] << 8);
        if (s == 0xFFFFu) {
            pos += 2;
            if (pos + 4 > (size_t)sz) break;
            s = (uint16_t)buf[pos] | ((uint16_t)buf[pos + 1] << 8);
        }
        uint16_t e = (uint16_t)buf[pos + 2] | ((uint16_t)buf[pos + 3] << 8);
        pos += 4;
        if (e < s || pos + (size_t)(e - s + 1) > (size_t)sz) break;
        if (!have_first) { first_start = s; have_first = true; }
        for (uint32_t ad = s; ad <= e; ad++) {
            uint8_t b = buf[pos++];
            if (ad == 0x02E0u) { run_addr = (run_addr & 0xFF00u) | b; have_run = true; }
            else if (ad == 0x02E1u) { run_addr = (run_addr & 0x00FFu) | ((uint16_t)b << 8); have_run = true; }
            atari800_dram_poke(a, (uint16_t)ad, b);
        }
        segs++;
    }
    free(buf);

    if (!segs) {
        snprintf(msg, (size_t)msglen, "no valid segments in %s", path);
        return false;
    }
    uint16_t entry = have_run ? run_addr : first_start;
    if (run) {
        /* Redirect cleanly at an instruction boundary via m6502_init + 7-cycle
         * vector load? Even simpler: point the active stack return or wait until
         * the next SYNC cycle in step_cpu_core. Storing `pending_jump` lets the
         * currently executing instruction finish cleanly on the real bus before
         * jumping to `entry`. */
        a->pending_jump = true;
        a->jump_addr = entry;
    }
    snprintf(msg, (size_t)msglen, "Loaded %d segment(s) into DRAM%s ($%04X)",
             segs, run ? ", jumping to" : "", entry);
    return true;
}

/* Called when the 6502 reaches the copy routine's idle loop: hand it the next
 * piece of the file, an INIT call, or the final jump. */
static void xex_stage_next(atari800_t *a) {
    const uint16_t base = a->xex_base;
    if (!a->xex_seg_open) {
        if (a->xex_init) {
            a->xex_init = false;
            a->pending_jump = true;
            a->jump_addr = (uint16_t)(base + 16);
            return;
        }
        bool ok = false;
        while (a->xex_pos + 4 <= a->xex_len) {
            const uint8_t *b = a->xex_buf + a->xex_pos;
            uint16_t s = (uint16_t)(b[0] | (b[1] << 8));
            if (s == 0xFFFFu) { a->xex_pos += 2; continue; }
            uint16_t e = (uint16_t)(b[2] | (b[3] << 8));
            a->xex_pos += 4;
            if (e < s || a->xex_pos + (size_t)(e - s + 1) > a->xex_len) break;
            a->xex_seg_at = s;
            a->xex_seg_end = e;
            ok = true;
            break;
        }
        if (!ok) {
            free(a->xex_buf);
            a->xex_buf = NULL;
            a->xex_active = false;
            a->pending_jump = true;
            a->jump_addr = a->xex_have_run ? a->xex_run : a->xex_first;
            return;
        }
        a->xex_seg_open = true;
    }
    uint32_t n = a->xex_seg_end - a->xex_seg_at + 1;
    if (n > 0x60) n = 0x60;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t v = a->xex_buf[a->xex_pos++];
        uint32_t ad = a->xex_seg_at + i;
        if (ad == 0x02E0u) { a->xex_run = (uint16_t)((a->xex_run & 0xFF00u) | v); a->xex_have_run = true; }
        if (ad == 0x02E1u) { a->xex_run = (uint16_t)((a->xex_run & 0x00FFu) | (v << 8)); a->xex_have_run = true; }
        if (ad == 0x02E2u || ad == 0x02E3u) a->xex_init = true;
        atari800_dram_poke(a, (uint16_t)(base + 0x30 + i), v);
    }
    atari800_dram_poke(a, (uint16_t)(base + 6), (uint8_t)a->xex_seg_at);
    atari800_dram_poke(a, (uint16_t)(base + 7), (uint8_t)(a->xex_seg_at >> 8));
    atari800_dram_poke(a, (uint16_t)(base + 10), (uint8_t)n);
    a->xex_seg_at += n;
    if (a->xex_seg_at > a->xex_seg_end) a->xex_seg_open = false;
    a->pending_jump = true;
    a->jump_addr = base;
}

bool atari800_load_file(atari800_t *a, const char *path, bool run, char *msg, int msglen) {
    char info[128];
    bool bad = false;
    const char *kind = atari_file_inspect(path, info, sizeof(info), &bad);
    if (!kind || bad) {
        snprintf(msg, (size_t)msglen, "%s", info[0] ? info : "unsupported file type");
        return false;
    }
    if (!strcmp(kind, "disk")) {
        snprintf(msg, (size_t)msglen, "a diskette goes in a drive cabled to the computer, not in the computer");
        return false;
    }
    if (!strcmp(kind, "program"))
        return load_xex_into_dram(a, path, run, msg, msglen);

    return bench_cart_push_file(a, path, msg, msglen);
}

void atari800_set_pal_fitted(atari800_t *a, bool on) {
    a->pal = on;
    a->cpu_hz = on ? ATARI_PAL_CPU_HZ : ATARI_CPU_HZ;
    antic_set_pal(&a->antic, on);
    a->gtia.pal = on;
    a->frame_cycles = a->antic.lines * 114;
}
bool atari800_pal_fitted(const atari800_t *a) { return a->pal; }
double atari800_cpu_hz(const atari800_t *a) { return a->cpu_hz; }
int atari800_frame_cycles(const atari800_t *a) { return a->frame_cycles; }
double atari800_color_clock_hz(const atari800_t *a) { return 2.0 * a->cpu_hz; }
double atari800_subcarrier_hz(const atari800_t *a) { return a->pal ? ATARI_PAL_SUBCARRIER_HZ : 2.0 * a->cpu_hz; }

bool atari800_set_vbxe_fitted(atari800_t *a, bool on) {
#ifdef HAVE_VBXE
    if (!a->xe || !a->vb.ok) return false;
    a->vb.fitted = on;
    if (!on) vbxe_board_release(a);
    if (a->p_xe_ya1 >= 0) a->sim.parts[a->p_xe_ya1].removed = on;
    atari800_rebuild(a);
    return true;
#else
    (void)a; (void)on;
    return false;
#endif
}

bool atari800_vbxe_fitted(const atari800_t *a) { return a->vb.fitted; }
bool atari800_vbxe_available(const atari800_t *a) { return a->xe && a->vb.ok; }

const uint32_t *atari800_vbxe_frame(const atari800_t *a) { return a->vb.fitted ? a->vb.frame : NULL; }



/* ------------------------------------------------------------------------ */
/* Fault Injection & Card Removal                                            */
/* ------------------------------------------------------------------------ */

static int part_card_id(const char *ref) {
    if (!strncmp(ref, "S1_", 3)) return CARD_RAM1;
    if (!strncmp(ref, "S2_", 3)) return CARD_RAM2;
    if (!strncmp(ref, "S3_", 3)) return CARD_RAM3;
    if ((ref[0] == 'A' || ref[0] == 'Z' || ref[0] == 'R' || ref[0] == 'L' || ref[0] == 'J') && ref[1] == '3')
        return CARD_CPU;
    if ((ref[0] == 'A' || ref[0] == 'Z' || ref[0] == 'R' || ref[0] == 'L' || ref[0] == 'J') && ref[1] == '4')
        return CARD_ROM;
    return -1;
}

void atari800_set_pin_fault(atari800_t *a, int pin, int fault) {
    if (pin < 0 || pin >= a->sim.npins) return;
    net_sim_set_pin_fault(&a->sim, pin, fault);
    atari800_rebuild(a);
}

void atari800_set_part_removed(atari800_t *a, int part, bool removed) {
    if (part < 0 || part >= a->sim.nparts) return;
    a->sim.parts[part].removed = removed;
    atari800_rebuild(a);
}

void atari800_set_passive_fault(atari800_t *a, int part, int rfault) {
    if (part < 0 || part >= a->sim.nparts) return;
    a->sim.parts[part].rfault = rfault;
    atari800_rebuild(a);
}

void atari800_set_card_removed(atari800_t *a, int card_id, bool removed) {
    if (card_id < 0 || card_id >= CARD_COUNT) return;
    a->card_removed[card_id] = removed;
    for (int i = 0; i < a->sim.nparts; i++) {
        if (part_card_id(a->sim.parts[i].ref) == card_id)
            a->sim.parts[i].removed = removed;
    }
    atari800_rebuild(a);
}

void atari800_clear_faults(atari800_t *a) {
    net_sim_t *s = &a->sim;
    for (int i = 0; i < s->npins; i++) s->pins[i].fault = PF_OK;
    for (int i = 0; i < s->nparts; i++) {
        s->parts[i].removed = false;
        s->parts[i].rfault  = RF_OK;
    }
    memset(a->card_removed, 0, sizeof(a->card_removed));
    reset_left_cart_sockets(a);
    atari800_rebuild(a);
}

/* Fault spec syntax:
 *   A302:removed      S1_Z505.14:gnd    A401.20:open    R403:open
 *   X101:open         CARD_RAM2:removed RESET:pressed   OPTION:pressed */
bool atari800_apply_fault_spec(atari800_t *a, const char *spec) {
    const char *colon = strchr(spec, ':');
    if (!colon) return false;
    char lhs[64];
    size_t n = (size_t)(colon - spec);
    if (n == 0 || n >= sizeof(lhs)) return false;
    memcpy(lhs, spec, n);
    lhs[n] = 0;
    const char *what = colon + 1;

    if (!strcasecmp(lhs, "POWER") && !strcmp(what, "cycle")) { atari800_power_on(a); return true; }

    /* Console switches */
    static const char *const sw_names[CON_SW_COUNT] = { "RESET", "START", "SELECT", "OPTION" };
    for (int sw = 0; sw < CON_SW_COUNT; sw++) {
        if (!strcasecmp(lhs, sw_names[sw])) {
            if (!strcmp(what, "pressed"))  { atari800_set_console_switch(a, sw, true);  return true; }
            if (!strcmp(what, "released") || !strcmp(what, "ok")) { atari800_set_console_switch(a, sw, false); return true; }
            return false;
        }
    }

    /* Whole plug-in card removal */
    static const char *const card_names[CARD_COUNT] = {
        "CARD_CPU", "CARD_ROM", "CARD_RAM1", "CARD_RAM2", "CARD_RAM3"
    };
    for (int c = 0; c < CARD_COUNT; c++) {
        if (!strcasecmp(lhs, card_names[c])) {
            if (!strcmp(what, "removed"))  { atari800_set_card_removed(a, c, true);  return true; }
            if (!strcmp(what, "inserted") || !strcmp(what, "ok")) { atari800_set_card_removed(a, c, false); return true; }
            return false;
        }
    }

    char *dot = strchr(lhs, '.');
    if (!dot) {
        int part = net_sim_find_part(&a->sim, lhs);
        if (part < 0) return false;
        if (!strcmp(what, "removed")) { atari800_set_part_removed(a, part, true);  return true; }
        if (!strcmp(what, "ok"))      { atari800_set_part_removed(a, part, false); atari800_set_passive_fault(a, part, RF_OK); return true; }
        if (!strcmp(what, "open"))    { atari800_set_passive_fault(a, part, RF_OPEN);  return true; }
        if (!strcmp(what, "short"))   { atari800_set_passive_fault(a, part, RF_SHORT); return true; }
        return false;
    }

    *dot++ = 0;
    int part = net_sim_find_part(&a->sim, lhs);
    if (part < 0) return false;
    int pin = atari800_pad_pin(a, part, dot);
    if (pin < 0) return false;
    if (!strcmp(what, "ok"))   { atari800_set_pin_fault(a, pin, PF_OK);   return true; }
    if (!strcmp(what, "open")) { atari800_set_pin_fault(a, pin, PF_OPEN); return true; }
    if (!strcmp(what, "gnd"))  { atari800_set_pin_fault(a, pin, PF_GND);  return true; }
    if (!strcmp(what, "vcc"))  { atari800_set_pin_fault(a, pin, PF_VCC);  return true; }
    return false;
}

/* ------------------------------------------------------------------------ */
/* Input Mapping (Host Keyboard & Console Switches)                          */
/* ------------------------------------------------------------------------ */

void atari800_key_down(atari800_t *a, int akey) {
    if (akey > 0 && akey < AKEY_COUNT && !a->keys[akey]) {
        a->keys[akey] = true;
        atari800_rebuild(a);
    }
}

void atari800_key_up(atari800_t *a, int akey) {
    if (akey > 0 && akey < AKEY_COUNT && a->keys[akey]) {
        a->keys[akey] = false;
        atari800_rebuild(a);
    }
}

void atari800_set_console_switch(atari800_t *a, int sw, bool pressed) {
    if (sw >= 0 && sw < CON_SW_COUNT && a->console_sw[sw] != pressed) {
        a->console_sw[sw] = pressed;
        atari800_rebuild(a);
    }
}

static const int akey_letters[26] = {
    AKEY_A, AKEY_B, AKEY_C, AKEY_D, AKEY_E, AKEY_F, AKEY_G, AKEY_H, AKEY_I,
    AKEY_J, AKEY_K, AKEY_L, AKEY_M, AKEY_N, AKEY_O, AKEY_P, AKEY_Q, AKEY_R,
    AKEY_S, AKEY_T, AKEY_U, AKEY_V, AKEY_W, AKEY_X, AKEY_Y, AKEY_Z
};

void atari800_host_char(int ch, int *out_akey, bool *out_shift) {
    *out_akey = AKEY_NONE;
    *out_shift = false;
    if (ch >= 'A' && ch <= 'Z') { *out_akey = akey_letters[ch - 'A']; return; }
    if (ch >= 'a' && ch <= 'z') { *out_akey = akey_letters[ch - 'a']; return; }
    if (ch >= '1' && ch <= '9') { *out_akey = AKEY_1 + (ch - '1'); return; }
    switch (ch) {
    case '0':  *out_akey = AKEY_0; break;
    case ' ':  *out_akey = AKEY_SPACE; break;
    case '\n':
    case '\r': *out_akey = AKEY_RETURN; break;
    case '!':  *out_akey = AKEY_1; *out_shift = true; break;
    case '"':  *out_akey = AKEY_2; *out_shift = true; break;
    case '#':  *out_akey = AKEY_3; *out_shift = true; break;
    case '$':  *out_akey = AKEY_4; *out_shift = true; break;
    case '%':  *out_akey = AKEY_5; *out_shift = true; break;
    case '&':  *out_akey = AKEY_6; *out_shift = true; break;
    case '\'': *out_akey = AKEY_7; *out_shift = true; break;
    case '@':  *out_akey = AKEY_8; *out_shift = true; break;
    case '(':  *out_akey = AKEY_9; *out_shift = true; break;
    case ')':  *out_akey = AKEY_0; *out_shift = true; break;
    case '<':  *out_akey = AKEY_LESS; break;
    case '>':  *out_akey = AKEY_GREATER; break;
    case '-':  *out_akey = AKEY_MINUS; break;
    case '=':  *out_akey = AKEY_EQUAL; break;
    case '+':  *out_akey = AKEY_PLUS; break;
    case '*':  *out_akey = AKEY_ASTERISK; break;
    case ';':  *out_akey = AKEY_SEMICOLON; break;
    case ':':  *out_akey = AKEY_SEMICOLON; *out_shift = true; break;
    case ',':  *out_akey = AKEY_COMMA; break;
    case '[':  *out_akey = AKEY_COMMA; *out_shift = true; break;
    case '.':  *out_akey = AKEY_PERIOD; break;
    case ']':  *out_akey = AKEY_PERIOD; *out_shift = true; break;
    case '/':  *out_akey = AKEY_SLASH; break;
    case '?':  *out_akey = AKEY_SLASH; *out_shift = true; break;
    case '\\': *out_akey = AKEY_PLUS; *out_shift = true; break;
    case '^':  *out_akey = AKEY_ASTERISK; *out_shift = true; break;
    case '_':  *out_akey = AKEY_MINUS; *out_shift = true; break;
    case '|':  *out_akey = AKEY_EQUAL; *out_shift = true; break;
    default: break;
    }
}

/* ------------------------------------------------------------------------ */
/* Metadata, Logic Probe, Monitor & Optical Screen OCR (--text)              */
/* ------------------------------------------------------------------------ */

static const part_meta_t *find_meta(const atari800_t *a, const char *ref) {
    if (a->xl) return xl_find_meta(a, ref);
    for (int i = 0; i < N_BOARD_PARTS; i++)
        if (!strcmp(board_parts[i].ref, ref)) return &board_parts[i];
    return NULL;
}

bool atari800_part_simulated(const atari800_t *a, int part) {
    const sim_part_t *p = &a->sim.parts[part];
    if (p->eval || p->commit || p->kind == PART_CONNECTOR || part == a->p_x101)
        return true;
    if (!strcmp(p->ref, "S204") || !strcmp(p->ref, "S205") ||
        !strcmp(p->ref, "S206") || !strcmp(p->ref, "S207"))
        return true;
    for (int i = 0; i < N_LINK_PARTS; i++)
        if (!strcmp(p->ref, link_parts[i])) return true;
    return false;
}

const char *atari800_part_label(const atari800_t *a, int part) {
    const part_meta_t *m = find_meta(a, a->sim.parts[part].ref);
    return m ? m->label : a->sim.parts[part].ref;
}

const char *atari800_part_info(const atari800_t *a, int part) {
    const part_meta_t *m = find_meta(a, a->sim.parts[part].ref);
    return m ? m->info : a->sim.parts[part].name;
}

const char *atari800_part_detail(const atari800_t *a, int part) {
    const part_meta_t *m = find_meta(a, a->sim.parts[part].ref);
    return m ? m->detail : NULL;
}

int atari800_part_role(const atari800_t *a, int part) {
    const part_meta_t *m = find_meta(a, a->sim.parts[part].ref);
    return m ? m->role : ROLE_OTHER;
}

int atari800_pad_pin(const atari800_t *a, int part, const char *pad) {
    if (part < 0 || part >= a->sim.nparts) return -1;
    const sim_part_t *p = &a->sim.parts[part];
    for (int i = 0; i < p->npins; i++) {
        int pi = p->first_pin + i;
        if (!strcmp(a->sim.bd->pads[pi].name, pad)) return pi;
    }
    return -1;
}

const char *atari800_connector_name(const atari800_t *a, int part) {
    const char *ref = a->sim.parts[part].ref;
    int nconns;
    const conn_meta_t *conns = conn_table(a, &nconns);
    for (int i = 0; i < nconns; i++)
        if (!strcmp(conns[i].ref, ref)) return conns[i].name;
    return NULL;
}

const char *atari800_pin_func(const atari800_t *a, int pin) {
    return (pin >= 0 && pin < a->sim.npins) ? a->pin_func[pin] : NULL;
}

bool atari800_net_simulated(const atari800_t *a, int net) {
    if (net < 0) return false;
    const net_sim_t *s = &a->sim;
    const sim_net_t *r = &s->nets[s->nets[net].root];
    if (r->rail) return true;
    for (int i = 0; i < r->npins; i++)
        if (s->pins[r->pins[i]].flags) return true;
    return false;
}

int atari800_net_state(const atari800_t *a, int net) {
    if (net < 0 || !atari800_net_simulated(a, net)) return NET_NONE;
    if (a->st_fight[net]) return NET_CONTENTION;
    uint32_t hi = a->st_hi[net], lo = a->st_lo[net], fl = a->st_float[net];
    if (hi && lo) return NET_PULSING;
    if (hi) return NET_HIGH;
    if (lo) return NET_LOW;
    if (fl) return NET_FLOATING;
    return NET_NONE;
}

void atari800_stats_reset(atari800_t *a) {
    memset(a->st_hi, 0, (size_t)a->sim.nnets * sizeof(uint32_t));
    memset(a->st_lo, 0, (size_t)a->sim.nnets * sizeof(uint32_t));
    memset(a->st_float, 0, (size_t)a->sim.nnets * sizeof(uint32_t));
    memset(a->st_fight, 0, (size_t)a->sim.nnets * sizeof(uint32_t));
    memset(a->pst_hi, 0, (size_t)a->sim.npins * sizeof(uint32_t));
    memset(a->pst_lo, 0, (size_t)a->sim.npins * sizeof(uint32_t));
    memset(a->pst_off, 0, (size_t)a->sim.npins * sizeof(uint32_t));
    memset(a->pst_weak, 0, (size_t)a->sim.npins * sizeof(uint32_t));
}

int atari800_pin_drive_state(const atari800_t *a, int pin) {
    uint32_t hi = a->pst_hi[pin] + a->pst_weak[pin], lo = a->pst_lo[pin];
    if (hi && lo) return NET_PULSING;
    if (hi) return NET_HIGH;
    if (lo) return NET_LOW;
    return NET_FLOATING;
}

void atari800_monitor(const atari800_t *a, uint32_t *out) {
    /* Check physical composite sync (VID_SYNC from A103 pin 6 / R306 / GTIA pin 25):
     * If GTIA or A103 is removed, R306 is open, X101 is broken, or >45,000 cycles
     * (~1.5 NTSC frames) elapsed without a CSYNC pulse, the CRT loses sync and shows
     * authentic analog static snow. (During the first ~1.5 frames of power-on reset,
     * before the first frame completes, show clean dark raster.) */
    bool mon_gnd_ok = a->pin_mon_gnd < 0 || (a->sim.pins[a->pin_mon_gnd].fault == PF_OK &&
                      a->sim.pins[a->pin_mon_gnd].root >= 0 &&
                      a->sim.nets[a->sim.pins[a->pin_mon_gnd].root].strength >= S_STRONG);
    bool lum_ok = a->pin_mon_lum < 0 || (a->sim.pins[a->pin_mon_lum].fault == PF_OK &&
                  a->sim.pins[a->pin_mon_lum].root >= 0 &&
                  a->sim.nets[a->sim.pins[a->pin_mon_lum].root].strength >= S_STRONG);
    bool vid_ok = a->pin_mon_vid < 0 || (a->sim.pins[a->pin_mon_vid].fault == PF_OK &&
                  a->sim.pins[a->pin_mon_vid].root >= 0 &&
                  a->sim.nets[a->sim.pins[a->pin_mon_vid].root].strength >= S_STRONG);
    bool mon_vid_ok = mon_gnd_ok && (lum_ok || vid_ok);
    bool has_sync = mon_vid_ok &&
                    !a->sim.parts[a->p_gtia].dead &&
                    (a->p_a103 < 0 || !a->sim.parts[a->p_a103].dead) &&
                    (a->p_q102 < 0 || !a->sim.parts[a->p_q102].dead) &&
                    a->sync_watchdog < 45000 &&
                    (a->sim.cycle < 30000 || (a->seen_csync_lo && a->seen_csync_hi));

    static uint32_t snow_seed = 0x13579BDFu;
    if (!has_sync) {
        for (int i = 0; i < GTIA_SCREEN_W * GTIA_SCREEN_H; i++) {
            snow_seed = snow_seed * 1664525u + 1013904223u;
            uint32_t g = ((snow_seed >> 24) & 0xFFu) * 5u / 8u;
            out[i] = 0xFF000000u | (g << 16) | (g << 8) | g;
        }
        return;
    }
#ifdef HAVE_VBXE
    /* With VBXE fitted the monitor is on its RGB output (sync still comes from the computer). The
     * board makes four pixels per color clock and this screen has two, so pairs are averaged. */
    if (a->vb.fitted && a->vb.frame) {
        for (int y = 0; y < GTIA_SCREEN_H; y++) {
            const uint32_t *sp = a->vb.frame + (y + 8) * VB_FRAME_W + 34 * 4 + VB_FRAME_DELAY;
            uint32_t *d = out + y * GTIA_SCREEN_W;
            for (int x = 0; x < GTIA_SCREEN_W; x++) {
                uint32_t p = sp[x * 2], q = sp[x * 2 + 1];
                d[x] = 0xFF000000u | (((p & 0xFEFEFEu) >> 1) + ((q & 0xFEFEFEu) >> 1) + (p & q & 0x010101u));
            }
        }
        return;
    }
#endif
    memcpy(out, a->screen, GTIA_SCREEN_W * GTIA_SCREEN_H * sizeof(uint32_t));
}

const char *atari800_cpu_status(const atari800_t *a) {
    const sim_part_t *p = &a->sim.parts[a->p_cpu];
    if (p->removed) return "removed";
    if (p->dead)    return "unpowered";
    if (!a->cpu_running) return "no clock";
    if (a->cpu_in_reset) return "in reset";
    if (a->cpu_pins & M6502_SYNC) {
        uint8_t op = M6502_GET_DATA(a->cpu_pins) & 0x1F;
        if (op == 0x02 || op == 0x12) return "JAMmed";
    }
    return "running";
}

void atari800_cpu_regs(const atari800_t *a, char *buf, int len) {
    snprintf(buf, (size_t)len, "PC=%04X A=%02X X=%02X Y=%02X SP=%02X P=%02X",
             a->cpu.PC, a->cpu.A, a->cpu.X, a->cpu.Y, a->cpu.S, a->cpu.P);
}

/* Read visible 40x24 GR.0 text directly from the rendered monitor pixels, matching
 * against the 1KB Atari International/ASCII font in AltirraOS 800 ($E000-$E3FF -> offset 0x0800).
 * Works purely from the pixel buffer, just like a human looking at the CRT. */
void atari800_print_text(const atari800_t *a) {
    /* $E000: offset 0x0800 of the 800's 10K OS, 0x2000 of the XL's 16K OS */
    const uint8_t *font = a->xl ? a->xl_os_rom + 0x2000 : a->os_rom + 0x0800;
    uint32_t *px = malloc(GTIA_SCREEN_W * GTIA_SCREEN_H * sizeof(uint32_t));
    atari800_monitor(a, px);

    /* Find the playfield background color (COLPF2) by taking the majority color
     * along a blank row inside the 320x192 GR.0 window (e.g. bottom row 23). */
    int x0 = 28, y0 = 24;
    uint32_t bg = px[(y0 + 23 * 8 + 4) * GTIA_SCREEN_W + (x0 + 300)];

    char lines[24][41];
    int last_nonempty = -1;

    for (int row = 0; row < 24; row++) {
        for (int col = 0; col < 40; col++) {
            uint8_t pat[8];
            for (int r = 0; r < 8; r++) {
                uint8_t b = 0;
                const uint32_t *line = px + (y0 + row * 8 + r) * GTIA_SCREEN_W + (x0 + col * 8);
                for (int bit = 0; bit < 8; bit++) {
                    if (line[bit] != bg) b |= (uint8_t)(0x80u >> bit);
                }
                pat[r] = b;
            }
            /* Match 8x8 glyph (normal or inverse video) against Atari internal screen codes 0..127 */
            int matched = -1;
            for (int sc = 0; sc < 128; sc++) {
                const uint8_t *g = font + sc * 8;
                if (!memcmp(pat, g, 8)) { matched = sc; break; }
                uint8_t inv[8];
                for (int r = 0; r < 8; r++) inv[r] = (uint8_t)~g[r];
                if (!memcmp(pat, inv, 8)) { matched = sc; break; }
            }
            char ch = '?';
            if (matched >= 0) {
                /* Convert Atari internal screen code to ASCII:
                 *   0..63   -> ASCII 32..95 (' '..'_')
                 *   64..95  -> control graphics -> '.'
                 *   96..127 -> ASCII 96..127 ('`'..DEL) */
                if (matched < 64) ch = (char)(matched + 32);
                else if (matched >= 96 && matched < 123) ch = (char)matched;
                else ch = '.';
            }
            lines[row][col] = ch;
        }
        int end = 40;
        while (end > 0 && lines[row][end - 1] == ' ') end--;
        lines[row][end] = 0;
        if (end > 0) last_nonempty = row;
    }

    for (int row = 0; row <= last_nonempty; row++)
        printf("%s\n", lines[row]);
    free(px);
}

/* ------------------------------------------------------------------------ */
/* Chip memory for the hex editor                                            */
/* ------------------------------------------------------------------------ */

static uint32_t rom_part_base(const atari800_t *a, int part, uint32_t *size) {
    if (a->xl) {
        if (part == a->p_xl_rom[0]) { *size = 0x4000; return 0xC000; }
        if (part == a->p_xl_rom[1]) { *size = 0x2000; return 0xA000; }
        *size = 0;
        return 0;
    }
    *size = 0x1000;
    if (part == a->p_rom_f)    return 0xF000;
    if (part == a->p_rom_e)    return 0xE000;
    if (part == a->p_rom_math) { *size = 0x0800; return 0xD800; }
    static const uint32_t lc_base[4] = { 0xB000, 0xA000, 0x9000, 0x8000 };
    for (int i = 0; i < 4; i++) if (part == a->p_lc_rom[i]) return lc_base[i];
    *size = 0;
    return 0;
}

bool atari800_part_memory(const atari800_t *a, int part, atari800_mem_t *m) {
    memset(m, 0, sizeof(*m));
    m->bit = -1;
    m->part = part;
    if (part < 0 || part >= a->sim.nparts) return false;
    const sim_part_t *p = &a->sim.parts[part];
    if (a->xl)
        for (int bit = 0; bit < 8; bit++)
            if (a->p_xl_ram[bit] == part) {
                m->kind = MEM_DRAM_BANK;
                m->base = 0;
                m->size = 0x10000;
                m->bit = bit;
                m->writable = true;
                snprintf(m->title, sizeof(m->title), "%s  4164 DRAM, bit %d of $0000-$FFFF", p->ref, bit);
                return true;
            }
    for (int slot = 0; slot < 3; slot++)
        for (int bit = 0; bit < 8; bit++)
            if (a->p_ram[slot][bit] == part) {
                m->kind = MEM_DRAM_BANK;
                m->index = slot;
                m->base = (uint32_t)slot * 0x4000u;
                m->size = 0x4000;
                m->bit = bit;
                m->writable = true;
                snprintf(m->title, sizeof(m->title), "%s  4116 DRAM, bit %d of $%04X-$%04X",
                         p->ref, bit, m->base, m->base + 0x3FFF);
                return true;
            }
    uint32_t size;
    uint32_t base = rom_part_base(a, part, &size);
    if (size) {
        const rom_chip_state_t *st = p->state;
        if (!st || !st->data) return false;           /* empty socket on a smaller cartridge */
        m->kind = MEM_ROM_PART;
        m->base = base;
        m->size = size;
        m->writable = true;
        snprintf(m->title, sizeof(m->title), "%s  %s ROM, $%04X-$%04X", p->ref,
                 size == 0x800 ? "2316" : size == 0x4000 ? "27128" : size == 0x2000 ? "2364" : "2332",
                 base, base + size - 1);
        return true;
    }
    return false;
}

uint8_t atari800_mem_read(const atari800_t *a, const atari800_mem_t *m, uint32_t off) {
    if (off >= m->size) return 0xFF;
    switch (m->kind) {
    case MEM_DRAM_BANK: return atari800_dram_peek(a, (uint16_t)(m->base + off));
    case MEM_ROM_PART: {
        const rom_chip_state_t *st = a->sim.parts[m->part].state;
        return (st && st->data) ? st->data[off] : 0xFF;
    }
    default:            return 0xFF;
    }
}

void atari800_mem_write(atari800_t *a, const atari800_mem_t *m, uint32_t off, uint8_t v) {
    if (off >= m->size || !m->writable) return;
    switch (m->kind) {
    case MEM_DRAM_BANK:
        atari800_dram_poke(a, (uint16_t)(m->base + off), v);
        break;
    case MEM_ROM_PART: {
        /* Every ROM chip reads a buffer the board owns (the OS copy or the cartridge image). */
        rom_chip_state_t *st = a->sim.parts[m->part].state;
        if (st && st->data) ((uint8_t *)(uintptr_t)st->data)[off] = v;
        net_sim_mark_dirty(&a->sim, m->part);
        break;
    }
    default: break;
    }
}

/* ------------------------------------------------------------------------ */
/* Logic analyzer: which chip model drives a probed net on the fast path     */
/* ------------------------------------------------------------------------ */

static int root_of(const net_sim_t *s, int part, int number) {
    if (part < 0) return -2;
    int pin = part_pin(&s->parts[part], number);
    return pin >= 0 ? s->pins[pin].root : -2;
}

int logic_source(const atari800_t *a, int pin) {
    const net_sim_t *s = &a->sim;
    if (pin < 0 || pin >= s->npins) return LS_NONE;
    int r = s->pins[pin].root;
    if (r < 0) return LS_NONE;
    if (s->nets[r].rail) {
        const char *n = s->nets[r].name ? s->nets[r].name : "";
        return strstr(n, "GND") ? LS_GND : strstr(n, "+5V") ? LS_VCC : LS_NONE;
    }
    for (int k = 0; k < 16; k++)
        if (r == root_of(s, a->p_cpu, cpu6502_addr_pins[k]) || r == root_of(s, a->p_antic, antic_addr_pins[k]))
            return LS_A0 + k;
    for (int k = 0; k < 8; k++)
        if (r == root_of(s, a->p_cpu, cpu6502_data_pins[k]) || r == root_of(s, a->p_antic, antic_data_pins[k]))
            return LS_D0 + k;
    if (r == root_of(s, a->p_cpu, 34)) return LS_RW;
    /* the XL's and XE's 6502C (SALLY) has R/W on pin 36 and HALT on pin 35 */
    if (a->xl && r == root_of(s, a->p_cpu, 36)) return LS_RW;
    if (a->xl && r == root_of(s, a->p_cpu, 35)) return LS_HALT;
    if (r == root_of(s, a->p_cpu, 7))  return LS_SYNC;
    if (r == root_of(s, a->p_cpu, 4))  return LS_IRQ;
    if (r == root_of(s, a->p_cpu, 6))  return LS_NMI;
    for (int k = 0; k < 8; k++) {
        if (r == root_of(s, a->p_pia, 2 + k))  return LS_PA0 + k;
        if (r == root_of(s, a->p_pia, 10 + k)) return LS_PB0 + k;
    }
    int j = net_sim_find_part((net_sim_t *)s, "J204");
    if (j >= 0) {
        if (r == root_of(s, j, 3)) return LS_SIO_IN;
        if (r == root_of(s, j, 5)) return LS_SIO_OUT;
        if (r == root_of(s, j, 7)) return LS_SIO_CMD;
        if (r == root_of(s, j, 8)) return LS_SIO_MOTOR;
        if (r == root_of(s, j, 9)) return LS_SIO_PROCEED;
    }
    for (int i = 0; i < s->nnets; i++)
        if (s->nets[i].root == r && s->nets[i].name) {
            const char *n = strrchr(s->nets[i].name, '$');
            n = n ? n + 1 : s->nets[i].name;
            if (!strcmp(n, "/HALT")) return LS_HALT;
        }
    return LS_NONE;
}

/* The 800XL board shares this file's chip callbacks and bus-cycle helpers. */
#include "atari800xl.c"
#include "atari130xe.c"
#include "xe_sockets.c"
#include "peripherals.c"
