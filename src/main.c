/* main.c - the fujibench command-line program: the simulator run headless, for tests and tools.
 * The bench to use by hand is the page in ui/.
 *
 * Usage:
 *   ./fujibench --headless FRAMES [--shot out.png] [--text] [--nets]
 *                     [--nobasic] [--fault SPEC]... [--at FRAME:SPEC]... [file]
 *
 * Environment:
 *   A800HW_TYPE=$'PRINT 2+2\n'   type text on the Atari 800 keyboard after boot
 *   A800HW_PASTE=$'10 PRINT 1\n'  paste text as the page's paste does: each key waits for the computer
 *   A800HW_COPY=1                 print the text screen as a copy of it would read
 *   A800HW_OS_ROM=file            a 10K OS image for the 800 in place of the built-in one
 *   A800HW_XL_OS_ROM=file         a 16K OS image for the 800XL/130XE in place of the built-in one
 *   A800HW_XL_BASIC_ROM=file      an 8K BASIC image for the 800XL/130XE in place of the built-in one
 *   A800HW_TYPE_AT=1400           frame to start typing at (default: just after boot)
 *                                 a '~' in the typed text waits 60 frames before the next key,
 *                                 '^x' types CTRL+x (^- and ^= are the cursor keys)
 *   A800HW_WAV=out.wav            record the audio of a headless run (44.1 kHz mono)
 *   A800HW_DUMP_RAM=ram.bin       after a headless run in fast mode, write the 48K RAM image
 *   A800HW_JOY=1:UF                 hold a joystick: port 1-4, then U D L R F (up down left right fire)
 *   A800HW_POWER=FN_                print the power state of every part whose ref starts with FN_
 *   A800HW_FN_TRACE=1             log every SIO command frame the FujiNet sees
 *   A800HW_FUJINET_SD=DIR         folder the FujiNet serves as its SD host
 *   A800HW_CPU_TRACE=path:start_frame:frames   one text line per instruction in those frames
 *   A800HW_CART_TRACE=1           log every access the cartridge sees on its control page ($D5xx)
 *   A800HW_PIN_SLICE=2000         run the first N cycles of every frame at pin level, as the UI does
 *   --tv-shot OUT.png [--tv ntsc|pal] [--tv-monitor] [--tv-cable rf|monitor|none] [--tv-off]
 *                                 headless: a television block cabled to the computer; its picture at the end.
 *                                 --tv-cable moves the cable without moving the set's input selector
 *   --save-disk PATH              after a headless run, save D1:'s diskette to PATH
 *   POWER:cycle (as an --at spec) switches the computer off and on
 *   DRIVE_CODE:1 (as --fault or --at) sets the 810's rear drive-code switches (0 = D1:)
 *   D1_REF... (as --fault or --at) a fault on the 810's boards: D1_Z101.11:open, D1_R125:open
 *   CABLE0:length=10,noise=200 sets the 810's SIO cable, CABLE1:... the FujiNet's plug
 *
 * Fault SPEC examples:
 *   A302:removed      S1_Z512.14:gnd    S2_Z505:removed    A401.20:open
 *   Z105:removed      R403:open         X101:open          CARD_RAM2:removed
 *   CARD_RAM3:removed RESET:pressed     OPTION:pressed */

#include "blocks/atari800/atari800.h"
#include "paste.h"
#include "cartridge.h"
#include "bench_cart.h"
#include "bench_fujinet.h"
#include "bench_drive.h"
#include "bench_1050.h"
#include "blocks/atari1050/atari1050.h"
#include "blocks/atari810/atari810.h"
#include "png_out.h"
#include "tv.h"
#include "vidout.h"
#include "bench_monitor.h"
#include "bench_joystick.h"
#include "blocks/joystick/joystick.h"
#include "apple2_bench.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

static struct {
    const char *file;
    bool nobasic;
    bool fuji_basic;
    bool m800;
    bool xl;
    bool xe;
    const char *shot;
    int  headless_frames;
    bool vbxe;
    const char *vbxe_shot;
    bool pal;
    const char *emmu;          /* --emmu custom|pal: the 130XE's U34/U35 build */
    const char *tv_shot;        /* PNG of what the TV set shows at the end of a headless run */
    int  tv_std;                /* -1: the set that matches the machine */
    bool tv_monitor;            /* use the monitor jack, not RF */
    const char *tv_cable;       /* where the set's cable is: "rf", "monitor" or "none"; NULL: the jack that suits its input */
    bool tv_off;                /* the set's mains switch is off */
    const char *faults[64];
    int  nfaults;
    int  fault_after;
    struct { int frame; const char *spec; } at[64];
    int  nat;
    int fast;               /* -1 default, 0 off, 1 on */
    const char *rom810;
    const char *rom1050;
    bool use1050;
    double warmup1050;      /* seconds the 1050 runs alone before the computer is switched on */
    const char *machine;        /* the Apple II Plus bench (apple2_bench.h) instead of an Atari */
    const char *a2_rom, *a2_chargen, *a2_p5, *a2_p6;
    int no_flux;
    int drive;              /* -1 default, 0 removed, 1 attached */
    bool fujinet;           /* plug the FujiNet into the SIO port */
    const char *fujinet_sd; /* folder served as the FujiNet's SD host */
    const char *save_disk;
    bool text, nets, regs;
    int  text_every;        /* print the screen text every N frames */
} args = { .fast = -1, .drive = -1, .tv_std = -1, .warmup1050 = 3.0 };

static atari800_t *board;

/* A spec for something other than the computer: the 810's boards (D1_), its rear switches, the
 * SIO cables. Returns -1 when the spec is the computer's, else 1 (taken) or 0 (refused). */
static int apply_bench_spec(const char *spec) {
    if (!strncasecmp(spec, "D1_", 3)) {
        block_t *d = bench_810();
        net_sim_t *s = d && d->cls->sim ? d->cls->sim(d) : NULL;
        return s && net_sim_apply_fault(s, spec);     /* the board's refs carry the D1_ */
    }
    if (!strncasecmp(spec, "DRIVE_CODE:", 11)) {
        const char *v = spec + 11;
        if (v[0] < '0' || v[0] > '3' || v[1]) return 0;
        char n[2] = { (char)(v[0] + 1), 0 };
        return bench_810() && !block_set(bench_810(), "drive", n);
    }
    if (!strncasecmp(spec, "CABLE0:", 7) || !strncasecmp(spec, "CABLE1:", 7)) {
        sio_cable_t *c = spec[5] == '0' ? bench_810_cable() : bench_fujinet_cable();
        return c && sio_cable_set_spec(c, spec + 7);
    }
    return -1;
}

static bool apply_spec(const char *spec) {
    int r = apply_bench_spec(spec);
    return r < 0 ? atari800_apply_fault_spec(board, spec) : r > 0;
}

static void apply_initial_faults(void) {
    for (int i = 0; i < args.nfaults; i++)
        if (!apply_spec(args.faults[i]))
            fprintf(stderr, "bad fault spec: %s\n", args.faults[i]);
}

static void report_contentions(void) {
    net_sim_t *s = &board->sim;
    int count = 0;
    for (int i = 0; i < s->nnets; i++) {
        if (!board->st_fight[i]) continue;
        printf("contention on net %s (%u steps)\n", s->nets[i].name, board->st_fight[i]);
        count++;
    }
    if (!count) printf("contentions: none\n");
}

/* A800HW_LA="J204.7,J204.5,J204.3": probe those pins on the logic analyzer, trigger on the first
 * one falling, and print what the record decodes to at the end (SIO command frames on the
 * second channel, byte count on the third). A800HW_LA_LOG=FILE also writes every recorded machine
 * cycle to FILE as text (la_headless_log), for comparing with a capture from a real machine. */
static char la_names[LA_CH][24];

static void la_headless_setup(const char *spec) {
    char buf[256];
    snprintf(buf, sizeof(buf), "%s", spec);
    for (char *t = strtok(buf, ","); t; t = strtok(NULL, ",")) {
        char *dot = strchr(t, '.');
        if (!dot) continue;
        char name[24];
        snprintf(name, sizeof(name), "%s", t);
        *dot = 0;
        int part = net_sim_find_part(&board->sim, t);
        int pin = part >= 0 ? part_pin(&board->sim.parts[part], atoi(dot + 1)) : -1;
        int ch = pin < 0 ? -1 : logic_add_pin(board, pin);
        if (ch < 0) fprintf(stderr, "LA: no pin %s.%s\n", t, dot + 1);
        else snprintf(la_names[ch], sizeof(la_names[ch]), "%s", name);
    }
    board->la.trig_kind = LT_FALL;
    board->la.trig_ch = 0;
    logic_start(&board->la, LA_ARMED, board->sim.cycle);
}

/* One line per recorded machine cycle: the cycle's number counted from the trigger (0 = the cycle
 * the first channel fell), address, data, flags (R read / W write, D DMA, S opcode fetch, I /IRQ
 * low, N /NMI low, V vertical blank, H held on WSYNC) and the channels' levels (0, 1, x floating). */
static void la_headless_log(const char *path) {
    const logic_t *la = &board->la;
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "LA: cannot write %s\n", path); return; }
    fprintf(f, "# fujibench logic analyzer, one line per machine cycle\n");
    fprintf(f, "# machine %s %s, cycle %.2f ns\n", board->xe ? "130XE" : board->xl ? "800XL" : "800",
            board->pal ? "PAL" : "NTSC", 1e9 / atari800_cpu_hz(board));
    fprintf(f, "# trigger %s\n", la->state >= LA_TRIGGERED ? "yes" : "no");
    fprintf(f, "# columns: cycle addr data flags");
    for (int c = 0; c < la->nch; c++) fprintf(f, " %s", la_names[c][0] ? la_names[c] : "CH");
    fprintf(f, "\n");
    int64_t t0 = la->state >= LA_TRIGGERED ? (int64_t)la->trig_at : 0;
    for (uint64_t s = logic_first(la); s < la->wr; s++) {
        uint32_t i = logic_ix(s);
        la_bus_t b = la->bus[i];
        char fl[9];
        int k = 0;
        fl[k++] = (b.flags & LB_READ) ? 'R' : 'W';
        if (b.flags & LB_DMA) fl[k++] = 'D';
        if (b.flags & LB_SYNC) fl[k++] = 'S';
        if (b.flags & LB_IRQ) fl[k++] = 'I';
        if (b.flags & LB_NMI) fl[k++] = 'N';
        if (b.flags & LB_VBL) fl[k++] = 'V';
        if (b.flags & LB_WSYNC) fl[k++] = 'H';
        fl[k] = 0;
        fprintf(f, "%lld %04X %02X %s ", (long long)((int64_t)s - t0), b.addr, b.data, fl);
        for (int c = 0; c < la->nch; c++)
            fputc(((la->unk[i] >> c) & 1) ? 'x' : ((la->lev[i] >> c) & 1) ? '1' : '0', f);
        fputc('\n', f);
    }
    fclose(f);
}

static void la_headless_report(void) {
    logic_t *la = &board->la;
    if (getenv("A800HW_LA_LOG")) la_headless_log(getenv("A800HW_LA_LOG"));
    static const char *st[] = { "off", "running", "armed", "triggered", "done" };
    printf("LA: %s, %llu samples, sources", st[la->state], (unsigned long long)la->wr);
    for (int c = 0; c < la->nch; c++) printf(" %d", la->src[c]);
    printf("\n");
    if (la->state < LA_TRIGGERED || la->nch < 3) return;
    static logic_byte_t out[4096], in[4096];
    uint64_t first = logic_first(la);
    int nout = logic_uart(la, 1, first, la->wr, 94.0, out, 4096);
    int nin = logic_uart(la, 2, first, la->wr, 94.0, in, 4096);
    printf("LA: trigger at +%llu, %d bytes out, %d bytes in\n",
           (unsigned long long)(la->trig_at - first), nout, nin);
    for (int i = 0; i + 4 < nout; ) {
        uint32_t ci = logic_ix(out[i].start);
        if ((la->lev[ci] & 1) || (la->unk[ci] & 1)) { i++; continue; }   /* not under COMMAND low */
        uint8_t f[5];
        for (int k = 0; k < 5; k++) f[k] = out[i + k].value;
        unsigned ck = 0;
        for (int k = 0; k < 4; k++) { ck += f[k]; ck = (ck & 0xFF) + (ck >> 8); }
        char name[96];
        logic_sio_frame_name(f, name, sizeof(name));
        printf("LA: command %s [%s]\n", name, ck == f[4] ? "checksum ok" : "BAD checksum");
        i += 5;
    }
    unsigned nsync = 0, ndma = 0, nwr = 0, nfast = 0;
    for (uint64_t i = first; i < la->wr; i++) {
        la_bus_t b = la->bus[logic_ix(i)];
        nsync += !!(b.flags & LB_SYNC); ndma += !!(b.flags & LB_DMA);
        nwr += !(b.flags & LB_READ); nfast += !!(b.flags & LB_FAST);
    }
    printf("LA: bus cycles: %u opcode fetches, %u DMA, %u writes, %u on the fast path\n", nsync, ndma, nwr, nfast);
    int dump = getenv("A800HW_LA_DUMP") ? atoi(getenv("A800HW_LA_DUMP")) : 0;
    for (int i = 0; i < dump && first + (uint64_t)i < la->wr; i++) {
        la_bus_t b = la->bus[logic_ix(first + (uint64_t)i)];
        printf("LA: %6d %04X %02X %c%s%s\n", i, b.addr, b.data, (b.flags & LB_READ) ? 'R' : 'W',
               (b.flags & LB_DMA) ? " DMA" : "", (b.flags & LB_SYNC) ? " SYNC" : "");
    }
    printf("LA: first bytes in:");
    for (int i = 0; i < nin && i < 6; i++) printf(" %02X%s", in[i].value, in[i].framing_ok ? "" : "!");
    printf("\n");
}

/* The computer runs, stepping what is cabled to it; the blocks with no cable to it run beside it
 * for the same time on their own supplies. */
static void run_cycles(int cycles) {
    atari800_run(board, cycles);
    graph_run_beside(bench_graph(), &board->blk, (ps_t)((double)cycles * 1e12 / atari800_cpu_hz(board)));
}

static int run_headless(void) {
    char msg[256];
    const char *autoload_xex = NULL;
    if (args.file) {
        char info[128];
        bool bad = false;
        const char *kind = atari_file_inspect(args.file, info, sizeof(info), &bad);
        /* A file that cannot be loaded ends the run: carrying on would test something else. */
        if (!kind || bad) {
            fprintf(stderr, "%s: %s\n", args.file, info[0] ? info : "not a kind of file the bench loads");
            atari800_destroy(board);
            return 1;
        }
        if (!strcmp(kind, "disk")) {
            /* the diskette goes in the 810 (or with --1050 the 1050), which is cabled to the
             * computer unless --no-drive */
            bool in = args.use1050 ? bench_1050_insert_file(args.file, msg, sizeof(msg))
                                   : bench_810_insert_file(args.file, msg, sizeof(msg));
            if (!in) {
                fprintf(stderr, "%s: %s\n", args.file, msg);
                atari800_destroy(board);
                return 1;
            }
            if (args.drive != 0) {
                if (args.use1050) bench_1050_set_attached(board, true);
                else bench_810_set_attached(board, true);
            }
            if (args.use1050) {         /* the drive is switched on first, then the computer */
                if (args.warmup1050 > 0) bench_1050_run_alone(args.warmup1050);
                atari800_power_on(board);
            }
        } else if (!strcmp(kind, "cartridge")) {
            if (!atari800_load_file(board, args.file, false, msg, sizeof(msg))) {
                fprintf(stderr, "%s: %s\n", args.file, msg);
                atari800_destroy(board);
                return 1;
            }
        } else {
            autoload_xex = args.file;
        }
    }

    if (!args.fault_after) apply_initial_faults();

    if (getenv("A800HW_JOY")) {
        const char *j = getenv("A800HW_JOY");
        int port = j[0] - '1';
        uint8_t bits = 0;
        for (const char *c = j + 1; *c; c++)
            bits |= *c == 'U' ? JOY_UP : *c == 'D' ? JOY_DOWN : *c == 'L' ? JOY_LEFT : *c == 'R' ? JOY_RIGHT :
                    *c == 'F' ? JOY_FIRE : 0;
        if (port < 0 || port > 3 || j[1] != ':') fprintf(stderr, "bad A800HW_JOY: %s\n", j);
        else if (!bench_joystick_in(board, port)) fprintf(stderr, "A800HW_JOY: no stick in CTRL %d\n", port + 1);
        else joystick_set(bench_joystick_in(board, port), bits);
    }
    if (getenv("A800HW_LA")) la_headless_setup(getenv("A800HW_LA"));

    clock_t t0 = clock();
    const char *type_str = getenv("A800HW_TYPE");
    int type_idx = 0, next_key_frame = 0;
    int held_key = AKEY_NONE;
    bool held_ctrl = false;
    bool held_shift = false;
    int ready_frame = (int)(ATARI_READY_CYCLES / ATARI_CYCLES_PER_FRAME);
    if (board->xl) ready_frame = board->xe ? 210 : 280;   /* the XL OS reaches Ready later: ~200 (130XE), ~270 (800XL) */
    if (getenv("A800HW_PIN_SLICE")) board->pin_slice = atoi(getenv("A800HW_PIN_SLICE"));
    FILE *wav = getenv("A800HW_WAV") ? fopen(getenv("A800HW_WAV"), "wb") : NULL;
    uint32_t wav_n = 0;
    if (wav) { uint8_t hdr[44] = {0}; fwrite(hdr, 1, 44, wav); }
    int type_from = getenv("A800HW_TYPE_AT") ? atoi(getenv("A800HW_TYPE_AT")) : ready_frame + 5;

    paste_t hl_paste = {0};
    bool hl_paste_done = false;
    /* The headless set is the bench's own: a television block with a cable to one of the
     * computer's video jacks. */
    block_t *hl_set = NULL;
    tv_t *hl_tv = NULL;
    if (args.tv_shot) {
        bool pal = atari800_pal_fitted(board);
        hl_set = bench_monitor_add(args.tv_std >= 0 ? args.tv_std : (pal ? TV_STD_PAL : TV_STD_NTSC));
        hl_tv = monitor_tv(hl_set);
        hl_tv->channel_hz = vidlink_carrier_hz(pal);    /* the set is tuned to the computer's channel */
        if (args.tv_monitor) hl_tv->input = TV_IN_MONITOR;
        int cable = args.tv_monitor ? VCABLE_MONITOR : VCABLE_RF;
        if (args.tv_cable) cable = !strcmp(args.tv_cable, "none") ? VCABLE_NONE : !strcmp(args.tv_cable, "rf") ? VCABLE_RF : VCABLE_MONITOR;
        bench_monitor_set_cable(hl_set, board, cable);
        if (args.tv_off) hl_set->cls->power(hl_set, false);
    }
    int vbxe_pull_at = getenv("A800HW_VBXE_PULL_AT") ? atoi(getenv("A800HW_VBXE_PULL_AT")) : -1;
    for (int f = 0; f < args.headless_frames; f++) {
        if (f == vbxe_pull_at) {            /* pull the VBXE with the power off, as the toolbar button does */
            atari800_set_vbxe_fitted(board, false);
            atari800_power_on(board);
        }
        if (args.fault_after && f == args.fault_after)
            apply_initial_faults();

        for (int i = 0; i < args.nat; i++) {
            if (args.at[i].frame != f) continue;
            if (!strcmp(args.at[i].spec, "repair"))
                atari800_clear_faults(board);
            else if (!apply_spec(args.at[i].spec))
                fprintf(stderr, "bad fault spec: %s\n", args.at[i].spec);
        }

        if (autoload_xex && f == ready_frame) {
            if (atari800_load_file(board, autoload_xex, true, msg, sizeof(msg)))
                printf("%s\n", msg);
            else {
                fprintf(stderr, "%s: %s\n", autoload_xex, msg);
                atari800_destroy(board);
                return 1;
            }
        }

        /* Type characters from A800HW_TYPE cleanly through the physical CD4051 matrix:
         * POKEY's 2-scan debounce needs ~2-3 scanframes pressed and ~3 scanframes released. */
        if (type_str && f >= type_from) {
            if (held_key != AKEY_NONE && f >= next_key_frame) {
                atari800_key_up(board, held_key);
                if (held_shift) atari800_key_up(board, AKEY_LSHIFT);
                if (held_ctrl) atari800_key_up(board, AKEY_CTRL);
                held_key = AKEY_NONE;
                held_shift = held_ctrl = false;
                next_key_frame = f + 3;
            } else if (held_key == AKEY_NONE && type_str[type_idx] == '~' && f >= next_key_frame) {
                type_idx++;
                next_key_frame = f + 60;
            } else if (held_key == AKEY_NONE && type_str[type_idx] && f >= next_key_frame) {
                int ak = AKEY_NONE;
                bool sh = false, ctl = false;
                if (type_str[type_idx] == '^' && type_str[type_idx + 1]) { ctl = true; type_idx++; }
                atari800_host_char((unsigned char)type_str[type_idx++], &ak, &sh);
                if (ak != AKEY_NONE) {
                    if (ctl) atari800_key_down(board, AKEY_CTRL);
                    held_ctrl = ctl;
                    if (sh) atari800_key_down(board, AKEY_LSHIFT);
                    atari800_key_down(board, ak);
                    held_key = ak;
                    held_shift = sh;
                    next_key_frame = f + 3;
                }
            }
        }

        if (getenv("A800HW_PASTE")) {
            if (f == type_from) paste_begin(&hl_paste, board, getenv("A800HW_PASTE"));
            for (int part = 0; part < 8; part++) {      /* stepped as often as in real time */
                paste_step(&hl_paste, board);
                run_cycles(atari800_frame_cycles(board) / 8);
            }
            if (f >= type_from && !paste_busy(&hl_paste) && !hl_paste_done) {
                hl_paste_done = true;
                printf("paste: finished at frame %d, %d skipped\n", f, hl_paste.skipped);
            }
        } else
        run_cycles(atari800_frame_cycles(board));
        bench_fujinet_idle();
        if (hl_set && !monitor_run(hl_set, 0, 0))       /* nothing on the selected input: it scans noise */
            monitor_run_dead(hl_set, (double)atari800_frame_cycles(board) / atari800_cpu_hz(board));
        if (wav) {
            uint32_t wr = board->audio_wr;
            for (uint32_t rd = board->audio_rd; rd != wr; rd++, wav_n++) {
                float v = board->audio_ring[rd & (AUDIO_RING_SIZE - 1)] * 32767.0f;
                int16_t smp = (int16_t)(v > 32767.0f ? 32767 : v < -32768.0f ? -32768 : v);
                fwrite(&smp, 2, 1, wav);
            }
            board->audio_rd = wr;
        }
        if (args.text_every > 0 && (f + 1) % args.text_every == 0) {
            printf("--- frame %d\n", f + 1);
            atari800_print_text(board);
        }
    }
    if (getenv("A800HW_PASTE") && paste_busy(&hl_paste)) printf("paste: NOT finished, %zu characters left\n", paste_left(&hl_paste));
    if (getenv("A800HW_COPY")) {
        char *t = atari_screen_text(board);
        printf("copy:\n%s", t ? t : "(not a text screen)\n");
        free(t);
    }
    if (getenv("A800HW_LA")) la_headless_report();
    if (wav) {
        uint32_t data = wav_n * 2, rate = 44100, brate = 88200, fmt = 16, riff = 36 + data;
        uint16_t pcm = 1, ch = 1, align = 2, bits = 16;
        fseek(wav, 0, SEEK_SET);
        fwrite("RIFF", 1, 4, wav); fwrite(&riff, 4, 1, wav); fwrite("WAVEfmt ", 1, 8, wav);
        fwrite(&fmt, 4, 1, wav); fwrite(&pcm, 2, 1, wav); fwrite(&ch, 2, 1, wav);
        fwrite(&rate, 4, 1, wav); fwrite(&brate, 4, 1, wav); fwrite(&align, 2, 1, wav);
        fwrite(&bits, 2, 1, wav); fwrite("data", 1, 4, wav); fwrite(&data, 4, 1, wav);
        fclose(wav);
    }

    double elapsed = (double)(clock() - t0) / CLOCKS_PER_SEC;
    double emu_sec = (double)board->sim.cycle / ATARI_CPU_HZ;
    if (args.regs) {
        char rbuf[128];
        atari800_cpu_regs(board, rbuf, sizeof(rbuf));
        printf("CPU: %s  %s  (%.1f%% realtime)\n",
               atari800_cpu_status(board), rbuf, elapsed > 0 ? (emu_sec / elapsed * 100.0) : 0.0);
        for (int c = 0; c < 2; c++) {
            const sio_cable_t *cb = c == 0 ? bench_810_cable() : bench_fujinet_cable();
            if (!cb) continue;
            printf("SIO cable %d: %s, %.1f m, DATA IN RC %.2f us, %u noise glitches\n", c,
                   c == 0 ? "computer -> 810 SIO IN" : "FujiNet plug", cb->cfg.length_m,
                   cb->a_rise[SIO_DATA_IN] < 1.0f ? -1e6 / ATARI_CPU_HZ / log(1.0 - cb->a_rise[SIO_DATA_IN]) : 0.0,
                   cb->glitches);
        }
        if (bench_810_attached(board)) {
            char line[200];
            atari810_flux_report(bench_810(), line, sizeof line);
            printf("810 flux: %s\n", line);
        }
        if (bench_1050_attached(board)) {
            char line[300];
            atari1050_report(bench_1050(), line, sizeof line);
            printf("1050: %s\n", line);
        }
    }
    if (args.nets) report_contentions();
    if (getenv("A800HW_POWER")) {          /* power state of every part whose ref starts with the value */
        const char *pre = getenv("A800HW_POWER");
        for (int i = 0; i < board->sim.nparts; i++) {
            const sim_part_t *p = &board->sim.parts[i];
            if (strncmp(p->ref, pre, strlen(pre))) continue;
            printf("power %-8s %s%s\n", p->ref, p->dead ? "DEAD " : "ok   ",
                   p->power == PWR_NO_VCC ? "(no VCC)" : p->power == PWR_NO_GND ? "(no GND)" :
                   p->power == PWR_OFF ? "(off)" : "");
        }
    }
    if (args.text) atari800_print_text(board);
    /* A800HW_DUMP="0080:12,0700:40": RAM as hex, one line per range. An address in brackets is
     * followed as a pointer ("[0088]-[008C]" dumps from where $88/$89 point to where $8C/$8D point). */
    if (getenv("A800HW_DUMP")) {
        for (const char *q = getenv("A800HW_DUMP"); *q; ) {
            unsigned v[2] = { 0, 0 };
            bool ind[2] = { false, false }, len = false;
            for (int k = 0; k < 2; k++) {
                if (*q == '[') { ind[k] = true; q++; }
                v[k] = (unsigned)strtoul(q, (char **)&q, 16);
                if (*q == ']') q++;
                if (ind[k]) v[k] = atari800_dram_peek(board, (uint16_t)v[k]) | (unsigned)atari800_dram_peek(board, (uint16_t)(v[k] + 1)) << 8;
                if (k == 0) { if (*q == ':') len = true; else if (*q != '-') break; q++; }
            }
            unsigned end = len ? v[0] + v[1] : v[1];
            printf("dump %04X:", v[0]);
            for (unsigned ad = v[0]; ad < end && ad < 0x10000 && ad < v[0] + 4096; ad++) printf(" %02X", atari800_dram_peek(board, (uint16_t)ad));
            printf("\n");
            while (*q && *q != ',') q++;
            if (*q == ',') q++;
        }
    }
    if (args.save_disk) {
        bool ok = args.use1050 ? bench_1050_save_file(args.save_disk, msg, sizeof(msg))
                               : bench_810_save_file(args.save_disk, msg, sizeof(msg));
        fprintf(ok ? stdout : stderr, "%s\n", msg);
    }
    if (getenv("A800HW_DUMP_RAM") && board->fram) {
        FILE *fp = fopen(getenv("A800HW_DUMP_RAM"), "wb");
        if (fp) { fwrite(board->fram, 1, 0xC000, fp); fclose(fp); }
    }
    if (hl_tv) {
        printf("TV (%s set, %s): horizontal %s %.3f kHz, vertical %s %.2f Hz, color %s, burst %.1f IRE\n",
               hl_tv->standard == TV_STD_PAL ? "PAL" : "NTSC", hl_tv->input == TV_IN_RF ? "RF" : "monitor",
               hl_tv->h_locked ? "locked" : "NOT locked", hl_tv->h_freq / 1000.0f,
               hl_tv->v_locked ? "locked" : "ROLLING", hl_tv->v_freq, hl_tv->color_on ? "on" : "killed", hl_tv->burst_ire);
        if (!png_write_rgba(args.tv_shot, monitor_image(hl_set), TV_W, monitor_rows(hl_set)))
            fprintf(stderr, "failed writing %s\n", args.tv_shot);
    }
    if (args.vbxe_shot && atari800_vbxe_frame(board)) {
        const uint32_t *src = atari800_vbxe_frame(board);
        uint32_t *px = malloc(ATARI800_VBXE_W * ATARI800_VBXE_H * sizeof(uint32_t));
        memcpy(px, src, ATARI800_VBXE_W * ATARI800_VBXE_H * sizeof(uint32_t));
        if (!png_write_rgba(args.vbxe_shot, px, ATARI800_VBXE_W, ATARI800_VBXE_H))
            fprintf(stderr, "failed writing %s\n", args.vbxe_shot);
        free(px);
    }
    if (args.shot) {
        uint32_t *px = malloc(GTIA_SCREEN_W * GTIA_SCREEN_H * sizeof(uint32_t));
        atari800_monitor(board, px);
        if (!png_write_rgba(args.shot, px, GTIA_SCREEN_W, GTIA_SCREEN_H))
            fprintf(stderr, "failed writing %s\n", args.shot);
        free(px);
    }
    atari800_destroy(board);
    return 0;
}

static void usage(const char *prog) {
    printf("Usage: %s --headless FRAMES [options] [cart.rom | cart.car | prog.xex | disk.atr]\n"
           "The simulator from the command line, for tests and tools. The bench to use by hand is the\n"
           "page in ui/.\n"
           "  --headless FRAMES     run for FRAMES video frames\n"
           "  --nobasic             boot with Left Cartridge slot empty (Atari Memo Pad)\n"
           "  --fuji-basic          boot with the Fuji BASIC cartridge in the left slot\n"
           "  --800                 bench the Atari 800 board instead of the 800XL\n"
           "  --xl                  bench the Atari 800XL board (the default)\n"
           "  --xe                  bench the Atari 130XE board (128K) instead of the 800XL\n"
           "  --emmu custom|pal     130XE U34/U35: Atari's C025953 and no U35, or a PAL16L8 with U35 (default)\n"
           "  --text                print 40x24 screen text read optically from GTIA pixels\n"
           "  --text-every N        print the screen text every N frames as well\n"
           "  --shot FILE.png       save 384x240 NTSC monitor output to PNG\n"
           "  --regs                print 6502B status, registers, and simulation speed\n"
           "  --nets                report any nets that experienced bus contention\n"
           "  --fault SPEC          inject fault at power-on (repeatable)\n"
           "  --fault-after N       delay --fault injections until frame N\n"
           "  --at N:SPEC           inject fault or 'repair' at frame N\n"
           "  --fast / --no-fast    run chips directly while nothing is faulted (default on)\n"
           "  --810-rom FILE        run the 810 drive on this 2K firmware instead of the built-in one\n"
           "  --1050                use an Atari 1050 as D1: instead of the 810 (a disk image goes in it)\n"
           "  --1050-rom FILE       the 1050's 4K firmware ROM image (implies --1050; or A800HW_1050_ROM)\n"
           "  --1050-warmup SEC     run the 1050 alone this long before switching the computer on, as\n"
           "                        you would at a real desk (default 3; 0 = both at once: the OS can\n"
           "                        give up while the drive is still in its power-on self-test)\n"
           "  --a2-rom FILE         Apple II Plus system ROM, 12K (or A800HW_A2_ROM)\n"
           "  --a2-chargen FILE     Apple II Plus character generator, 2K (or A800HW_A2_CHARGEN)\n"
           "  --disk2-p5 FILE       Disk II card boot PROM, 256 bytes (or A800HW_A2_P5)\n"
           "  --disk2-p6 FILE       Disk II card sequencer PROM, 256 bytes (or A800HW_A2_P6)\n"
           "  --no-flux             hand the 810's controller whole bytes instead of reading magnetic flux\n"
           "  --drive / --no-drive  plug an empty 810 into the SIO cable / leave it off (a disk image plugs it in)\n"
           "  --fujinet             plug a FujiNet into the SIO port (it boots CONFIG on D1)\n"
           "  --fujinet-sd DIR      folder the FujiNet serves as its SD host\n"
           , prog);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--help") || !strcmp(a, "-h")) { usage(argv[0]); return 0; }
        else if (!strcmp(a, "--nobasic")) args.nobasic = true;
        else if (!strcmp(a, "--fuji-basic")) args.fuji_basic = true;
        else if (!strcmp(a, "--800"))     args.m800 = true;
        else if (!strcmp(a, "--xl"))      args.xl = true;
        else if (!strcmp(a, "--xe"))      args.xe = true;
        else if (!strcmp(a, "--text"))    args.text = true;
        else if (!strcmp(a, "--text-every") && i + 1 < argc) args.text_every = atoi(argv[++i]);
        else if (!strcmp(a, "--nets"))    args.nets = true;
        else if (!strcmp(a, "--regs"))    args.regs = true;
        else if (!strcmp(a, "--headless") && i + 1 < argc) args.headless_frames = atoi(argv[++i]);
        else if (!strcmp(a, "--shot")     && i + 1 < argc) args.shot = argv[++i];
        else if (!strcmp(a, "--fast"))    args.fast = 1;
        else if (!strcmp(a, "--no-fast")) args.fast = 0;
        else if (!strcmp(a, "--810-rom") && i + 1 < argc) { args.rom810 = argv[i + 1]; i++; }
        else if (!strcmp(a, "--1050")) args.use1050 = true;
        else if (!strcmp(a, "--1050-warmup") && i + 1 < argc) {
            char *end;
            double w = strtod(argv[++i], &end);
            if (*end || w < 0 || w > 60) { fprintf(stderr, "--1050-warmup takes 0..60 seconds\n"); return 1; }
            args.warmup1050 = w;
            args.use1050 = true;
        }
        else if (!strcmp(a, "--1050-rom") && i + 1 < argc) { args.rom1050 = argv[++i]; args.use1050 = true; }
        else if (!strcmp(a, "--a2-rom") && i + 1 < argc) args.a2_rom = argv[++i];
        else if (!strcmp(a, "--a2-chargen") && i + 1 < argc) args.a2_chargen = argv[++i];
        else if (!strcmp(a, "--disk2-p5") && i + 1 < argc) args.a2_p5 = argv[++i];
        else if (!strcmp(a, "--disk2-p6") && i + 1 < argc) args.a2_p6 = argv[++i];
        else if (!strcmp(a, "--apple2")) args.machine = "apple2plus";
        else if (!strcmp(a, "--machine") && i + 1 < argc) args.machine = argv[++i];
        else if (!strcmp(a, "--no-flux")) args.no_flux = 1;
        else if (!strcmp(a, "--drive")) args.drive = 1;
        else if (!strcmp(a, "--no-drive")) args.drive = 0;
        else if (!strcmp(a, "--fujinet")) args.fujinet = true;
        else if (!strcmp(a, "--vbxe")) args.vbxe = true;
        else if (!strcmp(a, "--pal")) args.pal = true;
        else if (!strcmp(a, "--emmu") && i + 1 < argc) args.emmu = argv[++i];
        else if (!strcmp(a, "--tv-shot") && i + 1 < argc) args.tv_shot = argv[++i];
        else if (!strcmp(a, "--tv") && i + 1 < argc) args.tv_std = !strcasecmp(argv[++i], "pal") ? TV_STD_PAL : TV_STD_NTSC;
        else if (!strcmp(a, "--tv-monitor")) args.tv_monitor = true;
        else if (!strcmp(a, "--tv-cable") && i + 1 < argc) args.tv_cable = argv[++i];
        else if (!strcmp(a, "--tv-off")) args.tv_off = true;
        else if (!strcmp(a, "--vbxe-shot") && i + 1 < argc) { args.vbxe = true; args.vbxe_shot = argv[++i]; }
        else if (!strcmp(a, "--fujinet-sd") && i + 1 < argc) args.fujinet_sd = argv[++i];
        else if (!strcmp(a, "--save-disk") && i + 1 < argc) args.save_disk = argv[++i];
        else if (!strcmp(a, "--fault-after") && i + 1 < argc) args.fault_after = atoi(argv[++i]);
        else if (!strcmp(a, "--fault") && i + 1 < argc) {
            if (args.nfaults < 64) args.faults[args.nfaults++] = argv[++i];
        } else if (!strcmp(a, "--at") && i + 1 < argc) {
            const char *v = argv[++i], *c = strchr(v, ':');
            if (c && args.nat < 64) {
                args.at[args.nat].frame = atoi(v);
                args.at[args.nat].spec  = c + 1;
                args.nat++;
            }
        } else if (a[0] != '-') {
            args.file = a;
        } else {
            fprintf(stderr, "unknown option: %s\n", a);
            return 1;
        }
    }

    bool with_basic = !args.nobasic;
    if (args.file) {
        char info[128];
        bool bad = false;
        const char *kind = atari_file_inspect(args.file, info, sizeof(info), &bad);
        if (kind && !strcmp(kind, "program"))
            with_basic = false;     /* Boot full 48K RAM without BASIC cart for .xex binaries */
    }
    if (args.machine) {
        if (strcmp(args.machine, "apple2plus")) { fprintf(stderr, "no machine called %s; there is apple2plus\n", args.machine); return 1; }
        return apple2_bench_headless(&(apple2_bench_opts_t){ .file = args.file, .frames = args.headless_frames,
                                                             .text = args.text, .regs = args.regs, .shot = args.shot,
                                                             .rom = args.a2_rom, .chargen = args.a2_chargen, .p5 = args.a2_p5, .p6 = args.a2_p6 });
    }
    board = args.xe ? atari800_create_xe(with_basic) :
            args.m800 && !args.xl ? atari800_create(with_basic) : atari800_create_xl(with_basic);
    /* the default bench, made through the graph: the computer, and a stick in each controller jack */
    graph_add(bench_graph(), &board->blk);
    bench_joysticks_default(board);

    if (args.fuji_basic) bench_cart_push_fuji(board);
    else if (with_basic && !board->xl) bench_cart_push_basic(board);  /* the 800 has no BASIC of its own */
    if (args.nets) board->full_net_stats = true;
    if (args.fast >= 0) board->fast_enabled = args.fast;
    {
        const char *rom810 = args.rom810 ? args.rom810 : getenv("A800HW_810_ROM");
        char msg810[1200];
        if (rom810) {
            if (bench_810_rom_file(rom810, msg810, sizeof(msg810))) printf("%s\n", msg810);
            else fprintf(stderr, "%s\n", msg810);
        }
        if (args.use1050) {             /* the 1050 runs only on a ROM image the user has */
            const char *rom1050 = args.rom1050 ? args.rom1050 : getenv("A800HW_1050_ROM");
            if (rom1050) {
                if (bench_1050_rom_file(rom1050, msg810, sizeof(msg810))) printf("%s\n", msg810);
                else fprintf(stderr, "%s\n", msg810);
            } else {
                fprintf(stderr, "1050: no ROM in U10 (give --1050-rom FILE or A800HW_1050_ROM)\n");
            }
            if (args.drive > 0) bench_1050_set_attached(board, true);
        } else {
        if (args.no_flux) block_set(bench_810(), "flux", "off");
        if (args.drive > 0) bench_810_set_attached(board, true);
        }
        if (args.fujinet_sd) bench_fujinet_set_sd(args.fujinet_sd);
        if (args.fujinet) bench_fujinet_set_attached(board, true);
    }
    if (args.pal) { atari800_set_pal_fitted(board, true); atari800_power_on(board); }
    if (args.emmu) {
        const char *why = block_set(&board->blk, "emmu", args.emmu);
        if (why) { fprintf(stderr, "--emmu: %s\n", why); return 2; }
        atari800_power_on(board);
    }
    if (args.vbxe && !atari800_set_vbxe_fitted(board, true))
        fprintf(stderr, "VBXE needs the 130XE (--xe) and a build with the VBXE core (Verilator)\n");
    /* Headless runs go faster than real time, so a network wait would stretch into an SIO timeout:
     * there the FujiNet answers in line (and the run stays repeatable). */
    if (args.headless_frames > 0) {
        if (!getenv("A800HW_FN_ASYNC")) setenv("A800HW_FN_SYNC", "1", 0);   /* ASYNC: as it runs in real time */
        return run_headless();
    }

    fprintf(stderr, "this program runs only headless: give --headless FRAMES (the bench to use by hand is the page in ui/)\n");
    atari800_destroy(board);
    return 2;
}
