/* atari800.h - complete modular Atari 800 board-level simulator:
 *   - Console Motherboard (CA014829): POKEY, 6520 PIA, 2x CD4051, 74LS42,
 *     74LS32, 2x 74LS243, CD4050B, X101 3.579545 MHz crystal, slots & ports
 *   - CPU Card (CA017173): 6502B, ANTIC, GTIA, 74LS02, 74LS74, 2x 74LS244
 *   - 10K ROM Personality Card (CA014803): 3x Mask ROMs, 74LS138, 74LS00, 74LS09
 *   - 3x 16K Dynamic RAM Cards (CA014802): 24x 4116 DRAMs, 3x 74LS10,
 *     6x 74LS158, 3x 74LS244 */
#ifndef ATARI800_H
#define ATARI800_H

#include "net_sim.h"
#include "ic_models.h"
#include "antic.h"
#include "gtia.h"
#include "pokey.h"
#include "pia6520.h"
#include "cartridge.h"
#include "graph/block.h"
#include "links/atari_cart.h"
#include "links/atari_controller.h"
#include "links/atari_sio.h"
#include "links/video.h"
#include "logic.h"
#include "sio_cable.h"
#include "board_data.h"
#include "chips_common.h"
#include "m6502.h"

#define SCOPE_SAMPLES   262144

/* Logic probe states over the most recent video frame. */
enum { NET_LOW = 0, NET_HIGH, NET_PULSING, NET_FLOATING, NET_CONTENTION, NET_NONE };

/* Scope sample bitmasks:
 *   bits 0..2: SC_LEVEL (digital logic 1), SC_FLOATING, SC_FIGHT
 *   bit  3:    SC_ANALOG (sample carries continuous 4-bit analog voltage in bits 4..7.)
 *   bits 4..7: 0..15 quantized analog level (composite video sync=0, black=4, white=15,
 *              chroma carrier, RF modulated envelope, or POKEY/speaker audio.) */
#define SC_LEVEL        0x01
#define SC_FLOATING     0x02
#define SC_FIGHT        0x04
#define SC_ANALOG       0x08
#define SC_AVAL_SHIFT   4

/* Visual chip roles for board color coding. */
enum {
    ROLE_RAM = 0,
    ROLE_ROM,
    ROLE_CUSTOM,    /* ANTIC, GTIA, POKEY */
    ROLE_CPU,       /* 6502B, 6520 PIA */
    ROLE_GLUE,      /* 74LSxx, CD405x */
    ROLE_CLOCK,     /* 74LS74, X101 */
    ROLE_OTHER
};

/* Atari 800 physical key IDs (1..57 matching Field Service Manual Page 7-38). */
enum {
    AKEY_NONE = 0,
    AKEY_ESC = 1, AKEY_1, AKEY_2, AKEY_3, AKEY_4, AKEY_5, AKEY_6, AKEY_7,
    AKEY_8, AKEY_9, AKEY_0, AKEY_LESS, AKEY_GREATER, AKEY_BACKSPACE,
    AKEY_BREAK = 15, AKEY_TAB, AKEY_Q, AKEY_W, AKEY_E, AKEY_R, AKEY_T,
    AKEY_Y, AKEY_U, AKEY_I, AKEY_O, AKEY_P, AKEY_MINUS, AKEY_EQUAL,
    AKEY_RETURN = 29, AKEY_CTRL, AKEY_A, AKEY_S, AKEY_D, AKEY_F, AKEY_G,
    AKEY_H, AKEY_J, AKEY_K, AKEY_L, AKEY_SEMICOLON, AKEY_PLUS, AKEY_ASTERISK,
    AKEY_CAPS = 43, AKEY_LSHIFT, AKEY_Z, AKEY_X, AKEY_C, AKEY_V, AKEY_B,
    AKEY_N, AKEY_M, AKEY_COMMA, AKEY_PERIOD, AKEY_SLASH, AKEY_ATARI,
    AKEY_RSHIFT = 56, AKEY_SPACE = 57,
    AKEY_COUNT
};

/* Console switch IDs (J114 / Power Supply board S204..S207). */
enum {
    CON_SW_RESET = 0,   /* S204: SYSTEM RESET (shorts /RNMI to GND) */
    CON_SW_START,       /* S207: START        (shorts CON_S0 to GND) */
    CON_SW_SELECT,      /* S206: SELECT       (shorts CON_S1 to GND) */
    CON_SW_OPTION,      /* S205: OPTION       (shorts CON_S2 to GND) */
    CON_SW_COUNT
};

/* Sub-card IDs for whole-card removal / reseating. */
enum {
    CARD_CPU = 0,
    CARD_ROM,
    CARD_RAM1,
    CARD_RAM2,
    CARD_RAM3,
    CARD_COUNT
};

#define ATARI_CPU_HZ            1789773.0
#define ATARI_CYCLES_PER_FRAME  (262 * 114)     /* 29,868 cycles (~59.92 Hz NTSC) */
#define ATARI_PAL_CPU_HZ        1773447.0       /* 3.546894 MHz / 2 */
#define ATARI_PAL_SUBCARRIER_HZ 4433618.75
#define ATARI_STEPS_PER_CYCLE   4               /* 4 half-oscillator steps per 1.79 MHz cycle */
#define ATARI_READY_CYCLES      2750000ULL      /* ~92 frames (~1.53 s) to Memo Pad / BASIC Ready */

/* Video tap record: bits 0-7 first half color, 8-15 second half color (GTIA palette index),
 * then flags. One record per 3.579545 MHz color clock. */
#define VTAP_SIZE    (1u << 19)
#define VTAP_SYNC    (1u << 16)   /* composite sync is at the sync tip */
#define VTAP_BURST   (1u << 17)   /* color burst is being sent */
#define VTAP_MON_OK  (1u << 18)   /* video reaches the monitor jack */
#define VTAP_RF_OK   (1u << 19)   /* the RF modulator is putting out a carrier */
#define VTAP_PAL_ODD (1u << 20)   /* PAL GTIA: this line uses the alternate delay taps */
#define VTAP_NO_SC   (1u << 21)   /* PAL GTIA: no subcarrier is reaching its PAL pin */

/* The VBXE 2.1 board on the bench: part and pin indices, the FPGA model and the SRAM's contents. */
typedef struct {
    bool ok, fitted, driving;
    int fpga, sram, mcu, j5;
    int f_a[16], f_d[8], f_an[3], f_ra[19], f_rd[8], f_rgb[3][7];
    int f_clk, f_rw, f_phi0, f_phi2, f_rdy, f_halt, f_ref, f_rst, f_csd, f_cfgdis, f_casinh;
    int f_irq, f_extsel, f_roe, f_rwe, f_rcs, f_led;
    int m_ra[19], m_rd[8], m_oe, m_we, m_cs, c_out;
    struct vbxe_fpga *chip;
    uint8_t *mem;
    uint32_t *frame;                /* what the RGB output showed, two pixels per color clock half */
    int step;                       /* which half of the color clock within the machine cycle */
    void *seen;                     /* what the chips last read and drove (vbxe_board.c) */
} vbxe_board_t;

typedef struct atari800 {
    net_sim_t   sim;
    uint32_t   *screen;             /* GTIA_SCREEN_W x GTIA_SCREEN_H RGBA */

    /* Video tap: one record per color clock for the TV model (see tv.h for the layout).
     * Written by the emulation thread, read by the UI thread. */
    uint32_t   *vtap;
    uint32_t    vtap_wr;

    /* Fast path: while nothing on the board is faulted, the chips run directly against a
     * memory map instead of through the netlist. Any fault drops back to pin level. */
    bool        fast_enabled;       /* user setting */
    bool        fast_active;        /* currently running the fast path */
    bool        healthy;            /* no faults, no pulled parts (recomputed on rebuild) */
    bool        fast_cpu_clock;     /* 6502 gets a clock this cycle (last cycle was not DMA) */
    bool        fast_board_ram;     /* fast_enter copied the board's DRAMs into fram; fast_leave puts them back */
    bool        fast_pokey_irq;     /* POKEY /IRQ as its pin showed it before last cycle's writes */
    bool        fast_rdy;           /* RDY as ANTIC drove it last cycle, which the 6502 takes now */
    uint8_t    *fram;               /* 48K RAM image while the fast path runs */
    uint8_t     kgrid[8];           /* pressed keys: bit c of row r */
    uint8_t     kmod_rows;          /* rows whose SHIFT/CTRL/BREAK key is held */
    uint64_t    fast_cycles, pin_cycles;
    int         pin_slice;          /* cycles per frame still run at pin level so probes stay live */

    /* LSI chip cores */
    m6502_t     cpu;
    uint64_t    cpu_pins;
    bool        cpu_in_reset;
    bool        cpu_running;
    bool        cpu_ticked;
    uint16_t    op_pc;          /* address of the instruction now executing (last SYNC fetch) */
    uint16_t    pc_hist[16];    /* recent instruction addresses, ring buffer */
    uint8_t     pc_hist_pos;
    uint64_t    instr_count;    /* instructions started since power-on */
    bool        pending_jump;
    uint16_t    jump_addr;
    /* Program file being loaded by the 6502 itself (see xex_stage_next). */
    uint8_t    *xex_buf;
    size_t      xex_len, xex_pos;
    uint16_t    xex_base;           /* where the copy routine sits */
    uint32_t    xex_seg_at, xex_seg_end;
    uint16_t    xex_run, xex_first;
    bool        xex_active, xex_seg_open, xex_init, xex_have_run, xex_have_first;
    uint8_t     seen_phi0;          /* bitmask of PHI0 levels seen this cycle */

    antic_t     antic;
    gtia_t      gtia;
    pokey_t     pokey;
    pia6520_t   pia;

    /* Part indices in sim.parts[] */
    int p_cpu, p_antic, p_gtia, p_pokey, p_pia;
    int p_rom_f, p_rom_e, p_rom_math;
    int p_x101, p_a103, p_a104, p_q102;
    int p_a201, p_a202, p_cr201, p_a203;
    int p_left_cart, p_right_cart;
    int p_lc_rom[4];                /* LC_U1..LC_U4 ($B000,$A000,$9000,$8000) on Left Cart PCB */
    int p_lc_rd5, p_lc_rd4, p_lc_edge;
    /* The bench: this machine's board with the devices' boards beside it (bench.c). */
    board_data_t *bench_bd;
    struct {                            /* each board on the bench: where it lies and which entries are its own */
        const board_data_t *bd;
        float dx, dy;
        int zone0, pad0, trace0, via0;
    } bench_part[4];
    int n_bench_part;
    /* The computer's SIO jack, and what the block cabled to it drives on its pins. */
    int p_sio_jack;
    drive_t jack_drv[SIO_PINS + 1];
    sio_jack_parts_t sio_parts;         /* the parts on the jack's lines, for a cable's model */
    uint8_t fast_sio_host[SIO_PINS + 1];   /* fast path: what the computer receives */
    bool fast_ok;                   /* the last run was allowed to use the fast path */
    uint8_t os_rom[0x2800];         /* OS ROM contents (A402, A403, A401 read this copy) */
    vbxe_board_t vb;                /* VBXE 2.1 board (vbxe_board.c) */
    int p_xe_ya1;                   /* 130XE: the crystal */
    int p_pal_y2;                   /* the 4.43 MHz PAL color crystal, where the board has one */
    bool pal;                       /* PAL parts fitted: ANTIC CO14887, GTIA CO14889, PAL crystal */
    double cpu_hz;                  /* machine cycle rate set by the master crystal */
    int frame_cycles;               /* machine cycles in one frame: 114 times ANTIC's line count */
    uint8_t xl_halt_latch;          /* XL/XE: /HALT as SALLY took it in for this cycle (1 = run) */
    uint8_t halt_told;              /* what ANTIC last put on /HALT (1 = it takes the next cycle) */
    uint32_t halt_late;             /* self-check: cycles ANTIC took or left against what it had put on /HALT */
    uint64_t xe_clkin_at;           /* 130XE: cycle of the last edge on FREDDIE's clock input */
    int p_ram[3][8];                /* [slot 0..2][bit 0..7] -> 4116 part index */
    int p_ram_mux[3][2];            /* [slot 0..2][0=Z503, 1=Z504] -> 74LS158 part index */
    int p_ram_z501[3];              /* [slot 0..2] -> 74LS10 part index */

    /* Physical video & audio output pins (A103 VID_LUM0..3 & VID_SYNC, A104 COMP_CHROMA & COMP_AUDIO,
     * J205 5-pin DIN Monitor Jack pins 1..5, and J105 internal console speaker.) */
    int pin_vid_lum[4], pin_vid_sync, pin_vid_col, pin_vid_comp;
    int pin_mon_lum, pin_mon_gnd, pin_mon_aud, pin_mon_vid, pin_mon_chr;
    int pin_rf_out, pin_pokey_aud, pin_consol_spk;
    bool seen_csync_lo, seen_csync_hi;
    bool seen_col_lo,   seen_col_hi;
    int  sync_watchdog;             /* cycles since last composite sync pulse */

    /* Real-time 44.1 kHz audio ring buffer (lock-free, one writer and one reader) */
    #define AUDIO_RING_SIZE 16384
    float    audio_ring[AUDIO_RING_SIZE];
    uint32_t audio_wr, audio_rd;
    /* Output chain as Altirra renders it: box average over 28 cycles (63.9 kHz), a 15 kHz
     * windowed-sinc low-pass, resampling to 44.1 kHz, then AC coupling. */
    float    audio_acc;              /* sum of the output level over the current 28 cycles */
    int      audio_acc_n;
    float    audio_fir_hist[64];     /* last 64 samples at 63.9 kHz */
    int      audio_fir_pos;
    float    audio_y_prev, audio_y_cur;  /* the two newest low-passed 63.9 kHz samples */
    double   audio_rs_phase;          /* position of the next 44.1 kHz output between them */
    float    audio_hp_prev, audio_lp;
    bool     audio_muted;

    /* Cached output bus values to avoid redundant pin updates */
    int32_t cache_cpu_addr, cache_cpu_data;
    uint64_t cpu_bus_pins;          /* what the CPU's bus pins show: they change only while PHI0 is low */
    bool     cpu_bus_run;
    int32_t cache_antic_addr, cache_antic_data;
    int32_t cache_gtia_data, cache_pokey_data, cache_pia_data;
    int     cache_gtia_lum, cache_gtia_csync, cache_gtia_consol, cache_gtia_col;

    /* Oscillator & clock state */
    int osc_level;

    /* The computer as a block. Its cartridge slots are ports: whatever is pushed into one is
     * another block, reached only through the slot's pins. Its SIO jack is a port too, after
     * the slots in ports[]. */
    block_t blk;
    port_t  ports[40];
    /* The two video jacks, after the SIO ports in ports[]: signal outputs (links/video.h). */
    port_t *video_port[2];              /* [0] the RF jack, [1] the monitor jack */
    video_jack_t video_jack[2];
    port_t *sio_port;                   /* the SIO jack, or NULL on a board without one */
    /* The socketed positions as ports (xe_sockets.c): on the 130XE the MMU, EMMU, DRAMs, OS ROM
     * and BASIC ROM; on the 800XL the OS ROM and BASIC ROM. */
    #define XS_MAX 20
    #define XS_PINS 28
    struct xe_socket {
        int part, npins, state;
        int kind;                       /* XK_*: what the board's chip in that position is */
        const ic_type_t *stock;         /* the board's own chip for that position */
        port_t *port;
        int pin[XS_PINS + 1];           /* sim pin of each hole */
        int role[XS_PINS + 1];          /* what the board's net at each hole carries (XR_*) */
        ic_type_t type;                 /* the socket part bound while a plug is in */
        char name[16], pins_list[256];
    } xs[XS_MAX];
    int nxs;
    /* pads a lead can be soldered to (xe_sockets.c): port, the pad's sim pin, the net's role */
    #define XT_MAX 4
    struct xe_tap { port_t *port; int pin, role; } xt[XT_MAX];
    int nxt;
    bool xs_any;                        /* some position holds a plug or nothing */
    bool xs_fast;                       /* the fast path can make its cycles on the sockets */
    bool xs_board_ram;                  /* ... with the board's own DRAMs and EMMU in their sockets */
    bool xs_mem_plug;                   /* a plug is in the MMU, EMMU or a DRAM position: the RAM is behind the sockets */
    bool xs_os_plug;                    /* U5 holds a plug or nothing: the OS ROM is not the board's */
    bool xs_basic_plug;                 /* U4 likewise, for the BASIC ROM */
    bool xs_mmu_chip;                   /* the board's own MMU decodes (no MMU position, or its chip in it) */
    bool xs_rom_only;                   /* only the ROM sockets differ from the board's own chips, no leads */
    bool xs_os_in, xs_basic_in;         /* a plug is in U5, in U4 */
    uint64_t xs_rom_prev;               /* the machine cycle of the last read a ROM socket's plug answered */
    bool xs_clock;                      /* xs_t0 is set */
    uint64_t xs_t0;                     /* the bench time (ps) of machine cycle 0, for the sockets' chips */
    port_t *xs_plug_port[XS_MAX + XT_MAX];
    int xs_nplug;
    bool pb6_wire;                      /* board mod: PIA pin 16 to U34 pin 12 */
    bool xe_custom_emmu;                /* U34 is Atari's C025953 (latches HALT itself) and U35 is not
                                         * fitted; otherwise the PAL16L8 with U35 (74LS95) latching HALT */
    /* the plugged holes that carry something, for the fast path's cycle (xs_update builds it) */
    #define XS_HOLES (XS_MAX * XS_PINS + XT_MAX)
    int xs_nh;
    port_t *xs_h_port[XS_HOLES];
    uint8_t xs_h_pin[XS_HOLES], xs_h_role[XS_HOLES];
    int16_t xs_h_next[XS_HOLES];        /* next hole of the same role, or -1 */
    int16_t xs_role_first[96];
    drive_t xs_last[96];                /* what the fast path last put on each role's holes */
    bool xs_fresh;                      /* xs_last matches the holes (cleared when the pin-level path wrote them) */
    uint8_t xs_sel_now;                 /* the selects of the fast path's current access */
    /* What the fast path has learned through the sockets' pins (xe_sockets.c), per CPU [0] or
     * ANTIC [1] access and address: the selects, and the byte that answered from behind the
     * sockets. An entry counts while its generation is the current one. */
    bool xs_learn;                      /* parameter socket_cycles: "learned" (true) or "all" */
    uint8_t xc_pb, xc_rd;
    bool xc_valid;
    uint16_t xc_gen;
    uint64_t xc_plug_quiet;             /* plug answers are not learned before this machine cycle */
    struct xc_entry { uint16_t gen, dgen; uint8_t sel, data; } xc[2][65536];
    /* The controller jacks, after the video jacks in ports[]: four on the 800, two on the XL and
     * XE. A stick reaches the machine only through one (links/atari_controller.h). */
    port_t *ctrl_port[4];
    int     nctrl;
    bool    sio_port_live;              /* the jack's pins carry what the port brought */
    struct cart_slot {
        int  part;                      /* the slot connector on the board */
        int  pin[CART_PINS + 1];        /* its pin for each finger, or -1 */
        int  fin_s4, fin_s5, fin_rd4, fin_rd5;  /* the finger each of the computer's lines is on, or 0 */
        bool driving;
        bool rd[2];                     /* it holds RD4 / RD5 high */
    } slot[2];
    int nslots;
    /* What the fast path knows of the slots, learned by reading them through their pins. */
    bool    f_rd4, f_rd5;
    uint8_t f_cart[0x4000];             /* $8000-$BFFF as the slots answer it */
    uint64_t f_valid;                   /* which 256-byte pages of it have been read since the banks last moved */

    /* Keyboard matrix switches, console switches, joysticks in ports 1-4 */
    bool keys[AKEY_COUNT];
    bool console_sw[CON_SW_COUNT];
    uint8_t joy[4];                 /* each controller jack's switch lines as last read from its pins (JOY_*) */
    bool card_removed[CARD_COUNT];

    /* Net indices cached for fast joins (keyboard, console switches) */
    int net_gnd, net_vcc, net_kr2;
    int net_kbr[8], net_kbc[8];
    int net_con[CON_SW_COUNT];

    /* Logic analyzer (logic.h) */
    logic_t  la;

    /* Oscilloscope & logic probe statistics */
    int      scope_pin;
    uint8_t  scope[SCOPE_SAMPLES];
    uint32_t scope_pos;
    int      st_countdown;
    bool     full_net_stats;
    uint32_t *st_hi, *st_lo, *st_float, *st_fight;
    bool      pin_stats;
    uint32_t *pst_hi, *pst_lo, *pst_off, *pst_weak;

    /* Connector pin function descriptions */
    const char **pin_func;
    char       **conn_strings;

    /* 800XL board (atari800_create_xl); unused on the 800 */
    bool    gtia_trig_pu;             /* GTIA's trigger pull-ups have been driven */
    bool    xl;
    bool    xl_halted;                /* SALLY's /HALT was low in the last cycle */
    int     p_q8, p_c49, p_r39, p_r40, p_l14;
    int     p_xl_j8, p_xl_j5, p_xl_j6, p_xl_u20, p_xl_r38;
    int     pin_xl_rf_pwr, pin_xl_rf_gnd;   /* J3 (RF modulator) supply and ground */
    int     p_xl_aud[9];              /* U1 R1 R4 R6 R7 R5 C17 C20 C23: the LM358 audio mixer */
    int     pin_xl_aud_rf;            /* J3 pin 3 */
    float   xl_aud_gp, xl_aud_gc;     /* POKEY and keyclick gains through the mixer */
    float   xl_aud_k1, xl_aud_k2, xl_aud_kc;   /* coupling high-pass coefficients per cycle */
    float   xl_aud_y1, xl_aud_x1, xl_aud_y2, xl_aud_x2, xl_aud_yc, xl_aud_xc;
    bool    xl_aud_ok;
    int     p_xl_mux[2], p_xl_rom[2], p_xl_ram[8];
    int     p_xl_osc_part[10];
    uint32_t xl_osc_sig;              /* fault signature the oscillator was last solved for */
    bool    xl_osc_runs;
    int     xl_osc_dc_level;          /* OSC level when it does not oscillate (-1 floating) */
    double  xl_osc_v, xl_osc_lo, xl_osc_hi;
    double  xl_rc_v;                  /* C49 voltage (power-on reset) */
    uint8_t xl_rc_hi;
    /* 130XE board (atari800_create_xe): an XL with FREDDIE, the EMMU and a second RAM bank */
    bool    xe;
    int     p_xe_ram[16];             /* U9-U16 main bank D0-D7, U26-U33 extended bank D0-D7 */
    int     p_xe_freddie, p_xe_emmu, p_xe_c200, p_xe_r200, p_xe_u35;
    uint8_t *xe_ext;                  /* extended bank (4 x 16K) while the fast path runs */
    double  xe_top_v;                 /* C200's driven end: the R39/R40 junction */
    uint8_t xl_os_rom[0x4000];        /* U5 reads this copy */
    uint8_t xl_basic_rom[0x2000];     /* U4 reads this copy */
} atari800_t;

atari800_t *atari800_create(bool with_basic);
atari800_t *atari800_create_xl(bool with_basic);
atari800_t *atari800_create_xe(bool with_basic);
void        atari800_destroy(atari800_t *a);
void        atari800_power_on(atari800_t *a);
void        atari800_rebuild(atari800_t *a);
void        atari800_run(atari800_t *a, int cycles);
bool        atari800_fast_active(const atari800_t *a);

/* Fault injection & repair */
void atari800_set_pin_fault(atari800_t *a, int pin, int fault);
void atari800_set_part_removed(atari800_t *a, int part, bool removed);
void atari800_set_passive_fault(atari800_t *a, int part, int rfault);
void atari800_set_card_removed(atari800_t *a, int card_id, bool removed);
void atari800_clear_faults(atari800_t *a);
bool atari800_apply_fault_spec(atari800_t *a, const char *spec);

/* Input: keyboard, console switches (RESET/START/SELECT/OPTION), joystick */
void atari800_key_down(atari800_t *a, int akey);
void atari800_key_up(atari800_t *a, int akey);
void atari800_set_console_switch(atari800_t *a, int sw, bool pressed);
/* The switches of a stick on a controller jack, as the computer reads them in joy[]. A stick is
 * a block of its own (blocks/joystick); the computer reads only what its jack's pins carry. */
enum { JOY_UP = 1, JOY_DOWN = 2, JOY_LEFT = 4, JOY_RIGHT = 8, JOY_FIRE = 16 };
/* Controller jack 0-3 ("CTRL 1".."CTRL 4") as a port of family "atari-controller", or NULL. */
port_t *atari800_ctrl_port(atari800_t *a, int jack);
/* The computer as a block on the bench, one class per model (create, destroy, set "standard"). */
extern const block_class_t ATARI_800_BLOCK, ATARI_800XL_BLOCK, ATARI_130XE_BLOCK;
void atari800_host_char(int ch, int *out_akey, bool *out_shift);

/* Cartridges, Floppy Disks (.atr), & Binary Load (.xex) */
bool        atari800_load_file(atari800_t *a, const char *path, bool run, char *msg, int msglen);
/* A cartridge slot (0 is the left one), or NULL. A cartridge block is linked to it. */
port_t     *atari800_cart_port(atari800_t *a, int slot);
/* The computer's SIO jack as a port of family "atari-sio", or NULL. A block linked to it is on
 * the jack's 13 pins: it sees what the computer's board puts on each and what it drives comes
 * back onto them, at pin level and on the fast path alike. */
port_t     *atari800_sio_port(atari800_t *a);
/* 130XE: a socketed chip position ("U3" MMU, "U34" EMMU, "U9".."U16", "U26".."U33" DRAMs, "U5"
 * OS ROM) as a port of family "dip-20", "dip-16" or "dip-28" (links/chip_socket.h), or a pad for
 * a lead ("U8.35", "U8.36", "U8.39", "U8.40": the CPU's /HALT, R/W, PHI2, /RESET; family "lead",
 * links/flying_lead.h); NULL if there is none. A plug linked to a socket takes the position's
 * place on the board. */
port_t     *atari800_socket_port(atari800_t *a, const char *ref);
/* The computer's video jacks as signal output ports: "RF" of family "tv-rf" and "MONITOR" of
 * family "composite-video" (links/video.h). A set's input of the same family is linked to one. */
port_t     *atari800_rf_port(atari800_t *a);
port_t     *atari800_monitor_port(atari800_t *a);
/* Something was pushed into or pulled out of a slot, or its contents changed. */
void        atari800_slot_changed(atari800_t *a);
/* The byte a cartridge slot answers at $8000-$BFFF, if one holds that window. */
bool        atari800_cart_peek(const atari800_t *a, uint16_t ad, uint8_t *v);
/* VBXE 2.1 (130XE, builds with the FPGA model): fit the board as its install guide says, or take
 * it out again. False when this build or this machine cannot take it. */
bool        atari800_set_vbxe_fitted(atari800_t *a, bool on);
bool        atari800_vbxe_fitted(const atari800_t *a);
bool        atari800_vbxe_available(const atari800_t *a);   /* this machine can take one */
/* What the board's RGB output showed: ATARI800_VBXE_W x ATARI800_VBXE_H, 0xAABBGGRR, four pixels
 * per color clock over the whole line. NULL when it is not fitted. */
#define ATARI800_VBXE_W 912
#define ATARI800_VBXE_H 312
const uint32_t *atari800_vbxe_frame(const atari800_t *a);

/* Metadata, logic probe, diagnostics & screen text reader */
bool        atari800_part_simulated(const atari800_t *a, int part);
const char *atari800_part_label(const atari800_t *a, int part);
const char *atari800_part_info(const atari800_t *a, int part);
const char *atari800_part_detail(const atari800_t *a, int part);
int         atari800_part_role(const atari800_t *a, int part);
int         atari800_pad_pin(const atari800_t *a, int part, const char *pad);
const char *atari800_connector_name(const atari800_t *a, int part);
const char *atari800_pin_func(const atari800_t *a, int pin);
bool        atari800_net_simulated(const atari800_t *a, int net);

int         atari800_net_state(const atari800_t *a, int net);
void        atari800_stats_reset(atari800_t *a);
int         atari800_pin_drive_state(const atari800_t *a, int pin);
void        atari800_monitor(const atari800_t *a, uint32_t *out);
const char *atari800_cpu_status(const atari800_t *a);
void        atari800_cpu_regs(const atari800_t *a, char *buf, int len);
void        atari800_print_text(const atari800_t *a);
/* Memory held by a chip, for the hex editor. */
typedef enum { MEM_NONE = 0, MEM_DRAM_BANK, MEM_ROM_PART } atari800_mem_kind_t;
typedef struct {
    atari800_mem_kind_t kind;
    int      part;          /* board part, or -1 */
    int      index;         /* DRAM slot */
    uint32_t base, size;    /* address of byte 0 as the owning CPU sees it, and length */
    int      bit;           /* the data bit a 1-bit DRAM chip stores, else -1 */
    bool     writable;
    char     title[128];
} atari800_mem_t;

/* The memory a board part holds (DRAM chips show their whole bank). False for other parts. */
bool    atari800_part_memory(const atari800_t *a, int part, atari800_mem_t *m);
uint8_t atari800_mem_read(const atari800_t *a, const atari800_mem_t *m, uint32_t off);
void    atari800_mem_write(atari800_t *a, const atari800_mem_t *m, uint32_t off, uint8_t v);

uint8_t     atari800_dram_peek(const atari800_t *a, uint16_t addr);
void        atari800_dram_poke(atari800_t *a, uint16_t addr, uint8_t val);


/* Fit the PAL parts (ANTIC CO14887, GTIA CO14889, the PAL master crystal) or the NTSC ones.
 * Color also needs the board's 4.43 MHz oscillator, which only the 130XE board carries. */
void atari800_set_pal_fitted(atari800_t *a, bool on);
bool atari800_pal_fitted(const atari800_t *a);
double atari800_cpu_hz(const atari800_t *a);
int atari800_frame_cycles(const atari800_t *a);
double atari800_color_clock_hz(const atari800_t *a);    /* two per machine cycle */
double atari800_subcarrier_hz(const atari800_t *a);     /* what GTIA makes chroma from */

#endif
