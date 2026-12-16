/* web.c - the bench without a window, for a page to drive.
 *
 * One computer (Atari 800, 800XL or 130XE, NTSC or PAL), up to WC_MAX_TVS television sets of
 * either standard, a cartridge, an 810 drive, and the cables between them, behind a small C
 * interface a browser calls through WebAssembly. Nothing here draws:
 * the page asks for the set's picture as RGBA and shows it itself.
 *
 * The bench is the same one the window uses: the sets are television blocks on the bench graph
 * (blocks/monitor), a video cable is a graph link from one of the computer's video jacks to a
 * set's input, and the cartridge is the cartridge block pushed into the slot port.
 *
 * Threads: built with threads, every set runs on a thread of its own, as in the window, reading
 * the computer's video jack from its own place while the caller's thread runs the computer.
 * Built without them, wc_run runs the sets itself after each frame of the computer.
 *
 * Built by tools/build_web.sh, not by the project's CMakeLists.txt. */
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <emscripten.h>

#include "blocks/atari800/atari800.h"
#include "bench_cart.h"
#include "cartridge.h"
#include "vidout.h"
#include "blocks/monitor/monitor.h"
#include "blocks/joystick/joystick.h"
#include "blocks/apple2/apple2.h"
#include "blocks/disk2_card/disk2_card.h"
#include "blocks/disk2_drive/disk2_drive.h"
#include "blocks/floppy525/floppy525.h"
#include "blocks/atari810/atari810.h"
#include "blocks/atari_9vac/atari_9vac.h"
#include "sio_cable.h"
#include "paste.h"

#define WC_MAX_TVS 4
#define WC_EXPORT EMSCRIPTEN_KEEPALIVE

static atari800_t *board;               /* the computer on the bench when it is an Atari */
static block_t    *apple;               /* the computer on the bench when it is an Apple II Plus */
static bool        board_on;            /* the computer's supply; off = its clock does not run */
/* What the page pasted into the Apple's keyboard, typed a key at a time as the Apple takes them.
 * STOPGAP: the Atari's paste lives in paste.c; one keyboard path for every computer is to come. */
static char        apple_paste[8192];
static size_t      apple_paste_at, apple_paste_len;

double wc_cpu_hz(void);
int    wc_frame_cycles(void);
static block_t    *tvs[WC_MAX_TVS];     /* by id, 0..WC_MAX_TVS-1; NULL = no such set */
/* Each set's thread, and the lock that guards the set and its cable. */
static struct {
    pthread_t       th;
    pthread_mutex_t mx;
    atomic_bool     threaded, quit;
} tvt[WC_MAX_TVS];
static atomic_bool paused;              /* the bench is held: sets with nothing arriving keep their picture */
static paste_t     paste;
static uint64_t    frames_run;          /* computer frames since wc_init */
static double      work_ms, work_emu_s; /* time spent inside wc_run, and the Atari time it made */
static int         reset_hold;          /* frames left before the RESET key is let go */

/* ---- text out ---- */

static char   jbuf[16384];
static size_t jlen;

static void jput(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    if (jlen < sizeof jbuf) {
        int n = vsnprintf(jbuf + jlen, sizeof jbuf - jlen, fmt, ap);
        if (n > 0) jlen += (size_t)n;
        if (jlen > sizeof jbuf - 1) jlen = sizeof jbuf - 1;
    }
    va_end(ap);
}

/* ---- the bench ---- */

/* Makes the bench: an empty desk, no computer and no sets. Returns 1. A computer is put down
 * with wc_block_add. */
WC_EXPORT int wc_init(void) {
    static bool done;
    if (done) return 1;
    for (int i = 0; i < WC_MAX_TVS; i++) pthread_mutex_init(&tvt[i].mx, NULL);
    done = true;
    return 1;
}

/* Pulls the cables out of every set, each under its set's lock, before the computer they come
 * from leaves the bench. */
static void tvs_unplug(void) {
    for (int i = 0; i < WC_MAX_TVS; i++) {
        if (!tvs[i]) continue;
        pthread_mutex_lock(&tvt[i].mx);
        graph_unlink(bench_graph(), &tvs[i]->ports[MONITOR_PORT_VIDEO]);
        graph_unlink(bench_graph(), &tvs[i]->ports[MONITOR_PORT_ANTENNA]);
        pthread_mutex_unlock(&tvt[i].mx);
    }
}

/* Takes everything the page keeps for the computer off it, before the computer leaves the bench. */
static void computer_leaving(void) {
    paste_cancel(&paste, board);
    tvs_unplug();
    if (bench_cart_in(board)) bench_cart_pull(board);
    board->scope_pin = -1;
    board->pin_slice = 0;
    board = NULL;
    board_on = false;
    reset_hold = 0;
}

/* What the computer on the bench is: "800", "800XL", "130XE", or "" when there is none. */
WC_EXPORT const char *wc_machine_name(void) {
    if (apple) return "Apple II Plus";
    return !board ? "" : board->xe ? "130XE" : board->xl ? "800XL" : "800";
}
WC_EXPORT int wc_machine_pal(void) { return board && atari800_pal_fitted(board); }

/* Tells the sets the bench is held, so a set does not run on while the computer stands still. */
WC_EXPORT void wc_set_paused(int on) { atomic_store(&paused, on != 0); }

/* A set's own thread: it takes what its selected input has in short turns; with nothing
 * arriving for a while (no cable, the wrong input, the computer off) it scans noise. */
static void *tv_worker(void *arg) {
    int i = (int)(intptr_t)arg;
    double last_signal = emscripten_get_now();
    while (!atomic_load(&tvt[i].quit)) {
        bool dead = false;
        pthread_mutex_lock(&tvt[i].mx);
        uint32_t sent = tvs[i] ? monitor_run(tvs[i], 8192, 4) : 0;
        double now = emscripten_get_now();
        if (sent || atomic_load(&paused)) last_signal = now;
        else if (tvs[i] && now - last_signal > 130.0) {
            monitor_run_dead(tvs[i], 1.0 / 60.0);
            dead = true;
        }
        pthread_mutex_unlock(&tvt[i].mx);
        if (dead) usleep(16000);
        else if (!sent) usleep(1500);
    }
    return NULL;
}

/* The computer's power switch. Switching on is a cold start. Switched off, its clock stops and
 * its jacks carry nothing new, so a set cabled to it scans what a set with a dead input scans. */
WC_EXPORT void wc_power(int on) {
    if (apple) {
        if (on && !board_on) apple2_power_on(apple);
        if (!on) apple_paste_len = apple_paste_at = 0;
        board_on = on != 0;
        return;
    }
    if (!board) return;
    if (on && !board_on) atari800_power_on(board);
    if (!on) paste_cancel(&paste, board);
    board_on = on != 0;
}
WC_EXPORT int wc_powered(void) { return board_on; }

/* A cold start: the supply off and on again. */
WC_EXPORT void wc_power_cycle(void) {
    if (apple) { apple_paste_len = apple_paste_at = 0; apple2_power_on(apple); board_on = true; return; }
    if (!board) return;
    paste_cancel(&paste, board);
    atari800_power_on(board);
    board_on = true;
}

/* The RESET key, pressed for a few frames and let go. */
WC_EXPORT void wc_reset(void) {
    if (!board) return;
    atari800_set_console_switch(board, CON_SW_RESET, true);
    reset_hold = 6;
}

/* START, SELECT, OPTION and RESET as keys held by the caller: sw is 0 RESET, 1 START, 2 SELECT,
 * 3 OPTION. */
WC_EXPORT void wc_console(int sw, int down) {
    if (board && sw >= 0 && sw < CON_SW_COUNT) atari800_set_console_switch(board, sw, down != 0);
}

/* A key of the Atari's keyboard, by its number on the keyboard matrix (AKEY_*, 1..57). */
WC_EXPORT void wc_key(int akey, int down) {
    if (!board || akey <= AKEY_NONE || akey >= AKEY_COUNT) return;
    if (down) atari800_key_down(board, akey);
    else atari800_key_up(board, akey);
}

/* The key that types a character on this keyboard: its AKEY number, plus 256 when SHIFT is held
 * with it; 0 when the keyboard has no key for it. */
WC_EXPORT int wc_char_key(int ch) {
    int ak = AKEY_NONE;
    bool sh = false;
    atari800_host_char(ch, &ak, &sh);
    return ak | (sh ? 256 : 0);
}

/* A character typed on the Apple II Plus keyboard (the II Plus has keys for upper case only,
 * RETURN as 13, the arrows as 8 and 21). Returns 0 when its keyboard has no such key. */
WC_EXPORT int wc_type_char(int ch) {
    return apple && board_on ? apple2_type_char(apple, ch) : 0;
}

/* Types text on the keyboard, each key waiting for the computer to take the one before. */
WC_EXPORT void wc_paste(const char *text) {
    if (apple && board_on && text) {
        apple_paste_len = strlen(text) < sizeof apple_paste ? strlen(text) : sizeof apple_paste - 1;
        memcpy(apple_paste, text, apple_paste_len);
        apple_paste_at = 0;
        return;
    }
    if (board && board_on) paste_begin(&paste, board, text);
}
WC_EXPORT int wc_paste_left(void) { return apple ? (int)(apple_paste_len - apple_paste_at) : (int)paste_left(&paste); }

/* Runs the Apple for `cycles` of its clock, typing the next pasted key whenever it has taken the
 * last one. */
static void apple_run(int cycles) {
    while (cycles > 0) {
        if (apple_paste_at < apple_paste_len && apple2_keys_idle(apple)) {
            int ch = (unsigned char)apple_paste[apple_paste_at++];
            if (ch == '\n') ch = 13;
            if (ch >= 'a' && ch <= 'z') ch -= 32;
            apple2_type_char(apple, ch);
        }
        int n = cycles < APPLE2_FRAME_CYCLES / 8 ? cycles : APPLE2_FRAME_CYCLES / 8;
        apple2_run(apple, n);
        cycles -= n;
    }
}

/* The blocks with no cable to the running Atari (all of them while it is off) run beside it for
 * the same time on their own supplies: a drive on its wall supply keeps turning. */
static void run_beside(int cycles) {
    graph_run_beside(bench_graph(), board_on ? &board->blk : NULL, (ps_t)((double)cycles * 1e12 / atari800_cpu_hz(board)));
}

/* Runs the bench for n video frames of the computer and returns how many it ran. Each set then
 * takes what arrived on its selected input; a set with nothing arriving runs on noise. */
WC_EXPORT int wc_run(int n) {
    if (!board && !apple) return 0;
    double t0 = emscripten_get_now();
    int cyc = wc_frame_cycles();
    double frame_s = (double)cyc / wc_cpu_hz();
    for (int f = 0; f < n; f++) {
        if (apple) {
            if (board_on) apple_run(cyc);
        } else if (board_on) {
            if (paste_busy(&paste)) {
                for (int part = 0; part < 8; part++) {
                    paste_step(&paste, board);
                    atari800_run(board, cyc / 8);
                }
            } else {
                atari800_run(board, cyc);
            }
            if (reset_hold > 0 && --reset_hold == 0) atari800_set_console_switch(board, CON_SW_RESET, false);
        }
        if (board) run_beside(cyc);
        for (int i = 0; i < WC_MAX_TVS; i++)
            if (tvs[i] && !atomic_load(&tvt[i].threaded) && !monitor_run(tvs[i], 0, 0))
                monitor_run_dead(tvs[i], frame_s);
        frames_run++;
    }
    work_ms += emscripten_get_now() - t0;
    work_emu_s += n * frame_s;
    return n;
}

/* Runs the bench for `cycles` cycles of the computer's clock: a part of a video frame, or more
 * than one. The page runs it once per refresh of its display, for exactly the time that has
 * passed, so the beam moves on as smoothly as the display refreshes. What wc_run does at the end
 * of each frame (letting RESET go, the count of frames) happens here when a frame is completed,
 * wherever in the frame the calls fall. Returns how many frames were completed. */
static int run_part;    /* cycles wc_run_cycles has run of the computer's current frame */
WC_EXPORT int wc_run_cycles(int cycles) {
    if ((!board && !apple) || cycles <= 0) return 0;
    double t0 = emscripten_get_now();
    int cyc = wc_frame_cycles();
    double hz = wc_cpu_hz();
    int done = 0, left = cycles;
    while (left > 0) {
        if (run_part >= cyc) run_part = 0;
        int n = cyc - run_part;
        if (board && board_on && paste_busy(&paste)) {   /* the paste is stepped eight times a frame */
            int eighth = cyc / 8, to = (run_part / eighth + 1) * eighth;
            if (to > cyc) to = cyc;
            n = to - run_part;
            if (run_part % eighth == 0) paste_step(&paste, board);
        }
        if (n > left) n = left;
        if (board_on) { if (apple) apple_run(n); else atari800_run(board, n); }
        if (board) run_beside(n);
        for (int i = 0; i < WC_MAX_TVS; i++)
            if (tvs[i] && !atomic_load(&tvt[i].threaded) && !monitor_run(tvs[i], 0, 0))
                monitor_run_dead(tvs[i], n / hz);
        run_part += n;
        left -= n;
        if (run_part >= cyc) {
            if (board && board_on && reset_hold > 0 && --reset_hold == 0) atari800_set_console_switch(board, CON_SW_RESET, false);
            frames_run++;
            done++;
        }
    }
    work_ms += emscripten_get_now() - t0;
    work_emu_s += cycles / hz;
    return done;
}

/* The computer's clock in cycles a second, and the cycles in one of its video frames. */
WC_EXPORT double wc_cpu_hz(void) { return apple ? APPLE2_CPU_HZ : board ? atari800_cpu_hz(board) : 0; }
WC_EXPORT int wc_frame_cycles(void) { return apple ? APPLE2_FRAME_CYCLES : board ? atari800_frame_cycles(board) : 0; }

/* Seconds of the computer's time in one of its video frames. */
WC_EXPORT double wc_frame_seconds(void) {
    if (apple) return APPLE2_FRAME_CYCLES / APPLE2_CPU_HZ;
    return board ? (double)atari800_frame_cycles(board) / atari800_cpu_hz(board) : 1.0 / 60.0;
}

/* ---- television sets ---- */

static block_t *tv_at(int id) { return id >= 0 && id < WC_MAX_TVS ? tvs[id] : NULL; }

/* Puts a set on the bench: standard 0 an NTSC set, 1 a PAL set; switched on, tuned to the
 * channel a computer of its own standard sends on, selector on VIDEO IN, no cable. Returns its
 * id, or -1 when the bench is full. A set of the other standard than the computer shows what
 * such a set shows; nothing here matches them up. */
WC_EXPORT int wc_tv_add(int standard) {
    bool pal = standard == TV_STD_PAL;
    for (int i = 0; i < WC_MAX_TVS; i++) {
        if (tvs[i]) continue;
        block_t *m = monitor_create(pal ? TV_STD_PAL : TV_STD_NTSC);
        if (!m) return -1;
        if (!graph_add(bench_graph(), m)) { m->cls->destroy(m); return -1; }
        snprintf(m->name, sizeof m->name, "TV %d", i + 1);
        monitor_tv(m)->channel_hz = vidlink_carrier_hz(pal);
        monitor_tv(m)->input = TV_IN_MONITOR;
        pthread_mutex_lock(&tvt[i].mx);
        tvs[i] = m;
        pthread_mutex_unlock(&tvt[i].mx);
        atomic_store(&tvt[i].quit, false);
        atomic_store(&tvt[i].threaded, pthread_create(&tvt[i].th, NULL, tv_worker, (void *)(intptr_t)i) == 0);
        return i;
    }
    return -1;
}

WC_EXPORT void wc_tv_remove(int id) {
    block_t *m = tv_at(id);
    if (!m) return;
    if (atomic_load(&tvt[id].threaded)) {
        atomic_store(&tvt[id].quit, true);
        pthread_join(tvt[id].th, NULL);
        atomic_store(&tvt[id].threaded, false);
    }
    graph_remove(bench_graph(), m);
    m->cls->destroy(m);
    tvs[id] = NULL;
}

/* How many sets run on a thread of their own (0 in a build without threads). */
WC_EXPORT int wc_tv_threads(void) {
    int n = 0;
    for (int i = 0; i < WC_MAX_TVS; i++) n += tvs[i] && atomic_load(&tvt[i].threaded);
    return n;
}

/* The set's mains switch. */
WC_EXPORT void wc_tv_power(int id, int on) {
    block_t *m = tv_at(id);
    if (!m) return;
    pthread_mutex_lock(&tvt[id].mx);
    m->cls->power(m, on != 0);
    pthread_mutex_unlock(&tvt[id].mx);
}

/* The set's input selector: 0 antenna, 1 video in. */
WC_EXPORT void wc_tv_input(int id, int input) {
    block_t *m = tv_at(id);
    if (!m) return;
    pthread_mutex_lock(&tvt[id].mx);
    monitor_tv(m)->input = input ? TV_IN_MONITOR : TV_IN_RF;
    pthread_mutex_unlock(&tvt[id].mx);
}

/* Plugs a cable from one of the computer's jacks (0 RF, 1 MONITOR) into one of the set's inputs
 * (0 ANTENNA, 1 VIDEO IN). Returns "" when the bench took the cable, or the bench's reason for
 * refusing it; a refused cable joins nothing. */
WC_EXPORT const char *wc_tv_plug(int id, int jack, int input) {
    block_t *m = tv_at(id);
    if (!m || (!board && !apple)) return "no such set";
    port_t *from = apple ? (jack ? &apple->ports[APPLE2_PORT_VIDEO] : NULL)
                         : jack ? atari800_monitor_port(board) : atari800_rf_port(board);
    if (!from) return "the Apple II Plus has no RF jack";
    port_t *to = &m->ports[input ? MONITOR_PORT_VIDEO : MONITOR_PORT_ANTENNA];
    const char *why = link_refusal(from, to);
    if (why) return why;
    pthread_mutex_lock(&tvt[id].mx);
    link_t *l = graph_link(bench_graph(), from, to);
    pthread_mutex_unlock(&tvt[id].mx);
    return l ? "" : "the bench has no room for another cable";
}

/* Pulls the cable out of one of the set's inputs (0 ANTENNA, 1 VIDEO IN). */
WC_EXPORT void wc_tv_unplug(int id, int input) {
    block_t *m = tv_at(id);
    if (!m) return;
    pthread_mutex_lock(&tvt[id].mx);
    graph_unlink(bench_graph(), &m->ports[input ? MONITOR_PORT_VIDEO : MONITOR_PORT_ANTENNA]);
    pthread_mutex_unlock(&tvt[id].mx);
}

/* The picture on the set's screen: wc_tv_width() by wc_tv_rows(id) pixels, 4 bytes each in the
 * order R, G, B, A. The pointer may change from call to call (a set that is off shows its dark
 * screen). */
WC_EXPORT const uint32_t *wc_tv_image(int id) {
    block_t *m = tv_at(id);
    return m ? monitor_image(m) : NULL;
}
WC_EXPORT int wc_tv_width(void) { return TV_W; }
WC_EXPORT int wc_tv_rows(int id) {
    block_t *m = tv_at(id);
    return m ? monitor_rows(m) : 0;
}
/* Where the set's beam is: the fields it has drawn, plus the fraction of the current field's rows
 * it has painted. Read without the set's lock, as the screen is: a reading, for measuring how the
 * picture reaches the page. -1 when there is no such set. */
WC_EXPORT double wc_tv_beam(int id) {
    block_t *m = tv_at(id);
    if (!m) return -1;
    const tv_t *t = monitor_tv_const(m);
    int rows = t->rows > 0 ? t->rows : 1, row = t->row < 0 ? 0 : t->row >= rows ? rows - 1 : t->row;
    return (double)t->field + (double)row / rows;
}

/* ---- the cartridge ---- */

/* Pushes a cartridge into the slot from the bytes of a .car file or a raw 8K / 16K image, as the
 * window's file loader does. The computer is powered off and on, as it is by hand. Returns ""
 * or the reason the image was not taken. */
WC_EXPORT const char *wc_cart_insert(const uint8_t *data, int len, const char *name) {
    static char msg[256];
    if (!board || !data || len <= 0) return "no image";
    char path[96];
    const char *base = name && *name ? name : "cart.car";
    const char *slash = strrchr(base, '/');
    snprintf(path, sizeof path, "/tmp/%s", slash ? slash + 1 : base);
    FILE *f = fopen(path, "wb");
    if (!f) return "could not stage the image";
    size_t wrote = fwrite(data, 1, (size_t)len, f);
    fclose(f);
    if (wrote != (size_t)len) { remove(path); return "could not stage the image"; }
    msg[0] = 0;
    paste_cancel(&paste, board);
    bool ok = bench_cart_push_file(board, path, msg, sizeof msg);
    remove(path);
    if (ok) { board_on = true; return ""; }
    return msg[0] ? msg : "not a cartridge the bench takes";
}

/* Pushes one of the simulator's built-in cartridges into the slot: 1 the reference BASIC (8K),
 * 2 Fuji BASIC (16K). The computer is powered off and on, as it is by hand. Returns "" or why
 * it was not taken. */
WC_EXPORT const char *wc_cart_builtin(int which) {
    if (!board) return "no computer";
    if (which != 1 && which != 2) return "no such built-in cartridge";
    paste_cancel(&paste, board);
    if (bench_cart_in(board)) bench_cart_pull(board);
    if (which == 1) bench_cart_push_basic(board);
    else bench_cart_push_fuji(board);
    board_on = true;
    return "";
}

/* Pulls the cartridge out. The computer is powered off and on, as it is by hand. */
WC_EXPORT void wc_cart_remove(void) {
    if (!board) return;
    if (!bench_cart_in(board)) return;
    paste_cancel(&paste, board);
    bench_cart_pull(board);
    board_on = true;
}

/* ---- the oscilloscope ---- */

/* Puts the oscilloscope's probe on one of the computer's jacks: 0 takes it off, 1 the monitor
 * jack's composite video pin, 2 the RF jack's center pin, 3 the monitor jack's audio pin. The
 * trace is the board's own scope trace (the one the window's oscilloscope draws): while a probe
 * is on, the first cycles of every frame run at pin level so the pin is really sampled.
 * Returns 1, or 0 when this board has no such pin. */
WC_EXPORT int wc_scope_probe(int target) {
    if (!board) return 0;
    int pin = target == 1 ? board->pin_mon_vid : target == 2 ? board->pin_rf_out :
              target == 3 ? board->pin_mon_aud : -1;
    board->scope_pin = pin;
    board->scope_pos = 0;
    memset(board->scope, 0, sizeof board->scope);
    board->pin_slice = pin >= 0 ? 2000 : 0;
    return target == 0 || pin >= 0;
}
/* The trace: a ring of wc_scope_size() one-byte samples, wc_scope_pos() written so far (the
 * newest is at (pos - 1) mod size), wc_scope_rate() samples a second. In each byte bit 0 is the
 * logic level, bit 1 floating, bit 2 contention, and when bit 3 is set bits 4-7 are a voltage
 * in 16 steps (composite video: 0 sync tip, 4 black, 14 white). */
WC_EXPORT const uint8_t *wc_scope_samples(void) { return board ? board->scope : NULL; }
WC_EXPORT int wc_scope_size(void) { return SCOPE_SAMPLES; }
WC_EXPORT unsigned wc_scope_pos(void) { return board ? board->scope_pos : 0; }
WC_EXPORT double wc_scope_rate(void) { return board ? atari800_cpu_hz(board) * ATARI_STEPS_PER_CYCLE : 0; }

/* ---- blocks and cables ----
 *
 * Every block the page puts down by kind, the computer included, is made, set, cabled and taken
 * away through these, by its name on the bench (the name wc_bench_json lists). Taking the
 * computer away pulls its cables; the sets stay where they are and, with nothing arriving, scan
 * noise. */

static const block_class_t *const KINDS[] = { &ATARI_800_BLOCK, &ATARI_800XL_BLOCK, &ATARI_130XE_BLOCK, &APPLE2_BLOCK,
                                              &DISK2_CARD_BLOCK, &DISK2_DRIVE_BLOCK, &JOYSTICK_BLOCK, &ATARI810_BLOCK,
                                              &FLOPPY525_BLOCK, &ATARI_9VAC_BLOCK };

static bool is_computer(const block_class_t *cls) {
    return cls == &ATARI_800_BLOCK || cls == &ATARI_800XL_BLOCK || cls == &ATARI_130XE_BLOCK || cls == &APPLE2_BLOCK;
}

static char refusal[120];               /* why the last wc_block_add put nothing down */

static block_t *made[GRAPH_MAX_BLOCKS];         /* the blocks made by wc_block_add */

static int tv_index(const block_t *b) {
    for (int i = 0; i < WC_MAX_TVS; i++) if (b && tvs[i] == b) return i;
    return -1;
}

static block_t *block_named(const char *name) {
    graph_t *g = bench_graph();
    for (int i = 0; i < g->nblocks; i++)
        if (name && !strcmp(g->blocks[i]->name, name)) return g->blocks[i];
    return NULL;
}

/* Puts a block of a kind on the bench, with nothing cabled: "atari800", "atari800xl",
 * "atari130xe" (a computer, switched off, NTSC parts fitted), "joystick". Returns its name on the
 * bench ("Atari 800XL 1", "Joystick 2"), or "" with the reason in wc_block_refusal. */
WC_EXPORT const char *wc_block_add(const char *type) {
    static char name[24];
    const block_class_t *cls = NULL;
    for (size_t i = 0; i < sizeof KINDS / sizeof KINDS[0]; i++)
        if (type && !strcmp(KINDS[i]->type, type)) cls = KINDS[i];
    snprintf(refusal, sizeof refusal, "there is no block of the kind %s", type ? type : "(none)");
    if (!cls) return "";
    if (is_computer(cls) && (board || apple)) {
        snprintf(refusal, sizeof refusal, "this bench runs one computer: take the %s off the desk first",
                 apple ? apple->name : board->blk.name);
        return "";
    }
    snprintf(refusal, sizeof refusal, "the bench is full");
    int slot = -1;
    for (int i = 0; i < GRAPH_MAX_BLOCKS && slot < 0; i++) if (!made[i]) slot = i;
    if (slot < 0) return "";
    block_t *b = cls->create();
    if (!b) { snprintf(refusal, sizeof refusal, "out of memory"); return ""; }
    /* "<title> n", or "<type> n" when the title leaves no room for the number */
    const char *stem = strlen(cls->title) + 4 < sizeof b->name ? cls->title : cls->type;
    for (int n = 1; n < GRAPH_MAX_BLOCKS + 2; n++) {
        snprintf(b->name, sizeof b->name, "%s %d", stem, n);
        if (!block_named(b->name)) break;
    }
    if (!graph_add(bench_graph(), b)) { cls->destroy(b); return ""; }
    made[slot] = b;
    if (cls == &APPLE2_BLOCK) {
        apple = b;
        board_on = false;
    } else if (is_computer(cls)) {
        board = b->self;
        board_on = false;
    }
    refusal[0] = 0;
    snprintf(name, sizeof name, "%s", b->name);
    return name;
}

/* Why the last wc_block_add put nothing down. */
WC_EXPORT const char *wc_block_refusal(void) { return refusal; }

/* Sets one of a block's own parameters by its name on the bench ("Atari 800XL 1", "standard",
 * "PAL"). Returns "" when the block took it, or why not. */
WC_EXPORT const char *wc_block_set(const char *name, const char *key, const char *value) {
    const char *why = block_set(block_named(name), key, value);
    return why ? why : "";
}

/* Takes a block made by wc_block_add off the bench, cables and all. */
WC_EXPORT void wc_block_remove(const char *name) {
    block_t *b = block_named(name);
    for (int i = 0; b && i < GRAPH_MAX_BLOCKS; i++) {
        if (made[i] != b) continue;
        if (board && b == &board->blk) computer_leaving();
        if (b == apple) {
            tvs_unplug();
            apple = NULL;
            board_on = false;
            apple_paste_len = apple_paste_at = 0;
        }
        graph_remove(bench_graph(), b);
        b->cls->destroy(b);
        made[i] = NULL;
        return;
    }
}

/* Plugs a cable from one block's port into another's, by name ("Joystick 1" "PLUG", "800XL"
 * "CTRL 1"). Returns "" when the bench took it, or the bench's reason for refusing it. */
WC_EXPORT const char *wc_link(const char *block_a, const char *port_a, const char *block_b, const char *port_b) {
    block_t *a = block_named(block_a), *b = block_named(block_b);
    if (!a || !b) return "no such block";
    port_t *pa = block_port(a, port_a), *pb = block_port(b, port_b);
    const char *why = link_refusal(pa, pb);
    if (why) return why;
    int ta = tv_index(a), tb = tv_index(b);       /* a set's own thread reads its cable */
    if (ta >= 0) pthread_mutex_lock(&tvt[ta].mx);
    if (tb >= 0 && tb != ta) pthread_mutex_lock(&tvt[tb].mx);
    link_t *l = graph_link(bench_graph(), pa, pb);
    if (tb >= 0 && tb != ta) pthread_mutex_unlock(&tvt[tb].mx);
    if (ta >= 0) pthread_mutex_unlock(&tvt[ta].mx);
    if (l && !strcmp(pa->family, SIO_FAMILY)) {     /* an SIO cable: 1 m of it, as Atari made them */
        sio_cable_cfg_t cfg;
        sio_cable_defaults(&cfg, 1.0f);
        if (!sio_cable_link_attach(l, &cfg)) { graph_unlink(bench_graph(), pa); return "out of memory"; }
    }
    return l ? "" : "the bench has no room for another cable";
}

/* Pulls the cable out of a block's port. */
WC_EXPORT void wc_unlink(const char *block, const char *port) {
    block_t *b = block_named(block);
    port_t *p = b ? block_port(b, port) : NULL;
    if (!p) return;
    /* the far end may be a set, whose own thread reads the cable */
    const port_t *far = p->link ? (p->link->a == p ? p->link->b : p->link->a) : NULL;
    int ta = tv_index(b), tb = far ? tv_index(far->owner) : -1;
    if (ta >= 0) pthread_mutex_lock(&tvt[ta].mx);
    if (tb >= 0 && tb != ta) pthread_mutex_lock(&tvt[tb].mx);
    graph_unlink(bench_graph(), p);
    if (tb >= 0 && tb != ta) pthread_mutex_unlock(&tvt[tb].mx);
    if (ta >= 0) pthread_mutex_unlock(&tvt[ta].mx);
}

/* Puts a diskette (a .dsk, .do, .po or .woz file's bytes) in a Disk II drive on the bench, by its
 * name. Returns "" when the drive took it, or why not. */
WC_EXPORT const char *wc_disk2_insert(const char *drive, const uint8_t *data, int len, const char *filename) {
    static char msg[200];
    block_t *b = block_named(drive);
    if (!b || b->cls != &DISK2_DRIVE_BLOCK) return "no such drive";
    if (!disk2_drive_insert(b, data, len, filename, msg, sizeof msg)) return msg;
    return "";
}

/* Puts a ROM image (a file's bytes, from the owner) in a socket of a block on the bench: "rom"
 * (12K) or "chargen" (2K) on an Apple II Plus, "p5" or "p6" (256 bytes each) on a Disk II card.
 * Returns "" when the socket took it, or why not. A socket left empty shows what an empty socket
 * does on the real board. */
WC_EXPORT const char *wc_rom_set(const char *block, const char *socket, const uint8_t *data, int len) {
    static char msg[200];
    block_t *b = block_named(block);
    if (!b || len < 0) return "no such block";
    bool ok;
    if (b->cls == &APPLE2_BLOCK && !strcmp(socket, "rom")) ok = apple2_set_rom(b, data, (size_t)len, msg, sizeof msg);
    else if (b->cls == &APPLE2_BLOCK && !strcmp(socket, "chargen")) ok = apple2_set_chargen(b, data, (size_t)len, msg, sizeof msg);
    else if (b->cls == &DISK2_CARD_BLOCK && !strcmp(socket, "p5")) ok = disk2_card_set_p5(b, data, (size_t)len, msg, sizeof msg);
    else if (b->cls == &DISK2_CARD_BLOCK && !strcmp(socket, "p6")) ok = disk2_card_set_p6(b, data, (size_t)len, msg, sizeof msg);
    else return "this block has no such ROM socket";
    return ok ? "" : msg;
}

/* Takes the diskette out of a Disk II drive. */
WC_EXPORT void wc_disk2_eject(const char *drive) {
    block_t *b = block_named(drive);
    if (b && b->cls == &DISK2_DRIVE_BLOCK) disk2_drive_eject(b);
}

/* A Disk II drive's face: whether the spindle turns and where the head is, as JSON. */
WC_EXPORT const char *wc_disk2_json(const char *drive) {
    static char out[96];
    block_t *b = block_named(drive);
    if (!b || b->cls != &DISK2_DRIVE_BLOCK) return "{}";
    snprintf(out, sizeof out, "{\"spinning\":%s,\"halftrack\":%d}", disk2_drive_spinning(b) ? "true" : "false",
             disk2_drive_halftrack(b));
    return out;
}

static int jstr_into(char *out, size_t cap, const char *s);

/* Puts a diskette (an .atr file's bytes) in an Atari 810 on the bench, by its name. Returns ""
 * when the drive took it, or why not. */
WC_EXPORT const char *wc_810_insert(const char *drive, const uint8_t *data, int len, const char *filename) {
    static char msg[200];
    block_t *b = block_named(drive);
    if (!b || b->cls != &ATARI810_BLOCK || len < 0) return "no such drive";
    const char *base = filename && *filename ? filename : "disk.atr";
    const char *slash = strrchr(base, '/');
    if (!atari810_insert(b, data, (size_t)len, slash ? slash + 1 : base, false, msg, sizeof msg)) return msg;
    return "";
}

/* Takes the diskette out of an Atari 810. */
WC_EXPORT void wc_810_eject(const char *drive) {
    block_t *b = block_named(drive);
    if (b && b->cls == &ATARI810_BLOCK) atari810_eject(b);
}

/* An Atari 810's face: the diskette's label (null with the door empty), the BUSY light, the
 * head's track and the drive number its rear switches set, as JSON. */
WC_EXPORT const char *wc_810_json(const char *drive) {
    static char out[200];
    block_t *b = block_named(drive);
    if (!b || b->cls != &ATARI810_BLOCK) return "{}";
    int n = snprintf(out, sizeof out, "{\"busy\":%s,\"track\":%d,\"drive\":%d,\"disk\":",
                     atari810_motor(b) ? "true" : "false", atari810_track(b), atari810_drive_number(b));
    n += jstr_into(out + n, sizeof out - (size_t)n, atari810_disk_name(b));
    snprintf(out + n, sizeof out - (size_t)n, "}");
    return out;
}

/* The switches held on a joystick: bit 0 up, 1 down, 2 left, 3 right, 4 fire. */
WC_EXPORT void wc_joystick_set(const char *name, int bits) {
    block_t *b = block_named(name);
    if (b && b->cls == &JOYSTICK_BLOCK) joystick_set(b, (uint8_t)bits);
}

/* The graph audit (graph_audit): "" when the bench is blocks and cables only, else the first
 * fault found. */
WC_EXPORT const char *wc_audit(void) {
    static char why[160];
    why[0] = 0;
    graph_audit(bench_graph(), why, sizeof why);
    return why;
}

/* ---- what is on the bench ---- */

static void jstr(const char *s) {
    jput("\"");
    for (; s && *s; s++) {
        if (*s == '"' || *s == '\\') jput("\\%c", *s);
        else if ((unsigned char)*s < 0x20) jput(" ");
        else jput("%c", *s);
    }
    jput("\"");
}

static void jblock(const block_t *b, bool listed, const char *detail) {
    static const char *const kinds[] = { "wires", "signal", "media" }, *const dirs[] = { "both", "out", "in" };
    jput("{\"name\":");
    jstr(b->name);
    jput(",\"type\":");
    jstr(b->cls->type);
    jput(",\"title\":");
    jstr(b->cls->title);
    jput(",\"detail\":");
    if (detail) jstr(detail); else jput("null");
    jput(",\"in_graph_blocks\":%s,\"ports\":[", listed ? "true" : "false");
    for (int i = 0; i < b->nports; i++) {
        const port_t *p = &b->ports[i];
        jput("%s{\"name\":", i ? "," : "");
        jstr(p->name);
        jput(",\"family\":");
        jstr(p->family);
        jput(",\"kind\":\"%s\",\"dir\":\"%s\",\"pins\":%d,\"linked\":%s}", kinds[p->kind], dirs[p->dir],
             p->kind == PORT_WIRES ? p->npins : 0, p->link ? "true" : "false");
    }
    jput("]}");
}

/* The bench as JSON, read from the bench graph: every block with its ports, and every link.
 * "by_hand" lists what the page shows that no block or port stands for. */
WC_EXPORT const char *wc_bench_json(void) {
    graph_t *g = bench_graph();
    jlen = 0;
    jbuf[0] = 0;
    jput("{\"blocks\":[");
    int n = 0;
    for (int i = 0; i < g->nblocks; i++) {
        jput("%s", n++ ? "," : "");
        jblock(g->blocks[i], true, bench_block_detail(g->blocks[i]));
    }
    jput("],\"links\":[");
    for (int i = 0; i < g->nlinks; i++) {
        const link_t *l = &g->links[i];
        jput("%s{\"a\":{\"block\":", i ? "," : "");
        jstr(l->a->owner->name);
        jput(",\"port\":");
        jstr(l->a->name);
        jput("},\"b\":{\"block\":");
        jstr(l->b->owner->name);
        jput(",\"port\":");
        jstr(l->b->name);
        jput("},\"family\":");
        jstr(l->a->family);
        jput(",\"tight\":%s}", l->tight ? "true" : "false");
    }
    jput("],\"by_hand\":[\"the computer's power jack and supply\"]}");
    return jbuf;
}

/* A string as JSON (null for NULL) into out; returns the length written. */
static int jstr_into(char *out, size_t cap, const char *s) {
    if (cap < 8) return 0;
    if (!s) return snprintf(out, cap, "null");
    size_t n = 0;
    out[n++] = '"';
    for (; *s && n < cap - 3; s++)
        if (*s != '"' && *s != '\\' && (unsigned char)*s >= 0x20) out[n++] = *s;
    out[n++] = '"';
    out[n] = 0;
    return (int)n;
}

/* Live readouts as JSON: the processor's registers, whether the fast path is running, the
 * frames run, the cartridge in the slot, and each set's switch, selector and locks. */
static int tvs_json(char *out, size_t size);
WC_EXPORT const char *wc_status_json(void) {
    static char out[2048];
    if (apple) {
        char regs[128];
        apple2_cpu_regs(apple, regs, sizeof regs);
        int n = snprintf(out, sizeof out,
            "{\"power\":%s,\"regs\":\"%s\",\"fast\":false,\"frames\":%.0f,\"work_ms\":%.3f,\"work_emu_s\":%.6f,"
            "\"paste_left\":%d,\"machine\":\"Apple II Plus\",\"pal\":false,\"lines\":%d,\"cpu_hz\":%.0f,"
            "\"cart\":null",
            board_on ? "true" : "false", regs, (double)frames_run, work_ms, work_emu_s, wc_paste_left(),
            APPLE2_LINES, APPLE2_CPU_HZ);
        n += tvs_json(out + n, sizeof out - (size_t)n);
        snprintf(out + n, sizeof out - (size_t)n, "}");
        return out;
    }
    if (!board) return "{}";
    int n = snprintf(out, sizeof out,
        "{\"power\":%s,\"pc\":%u,\"a\":%u,\"x\":%u,\"y\":%u,\"s\":%u,\"p\":%u,\"fast\":%s,\"frames\":%.0f,"
        "\"work_ms\":%.3f,\"work_emu_s\":%.6f,\"paste_left\":%d,\"machine\":\"%s\",\"pal\":%s,\"lines\":%d,"
        "\"cpu_hz\":%.0f,\"cart\":",
        board_on ? "true" : "false", board->cpu.PC, board->cpu.A, board->cpu.X, board->cpu.Y, board->cpu.S,
        board->cpu.P, atari800_fast_active(board) ? "true" : "false", (double)frames_run, work_ms, work_emu_s,
        (int)paste_left(&paste), wc_machine_name(), atari800_pal_fitted(board) ? "true" : "false",
        board->antic.lines, atari800_cpu_hz(board));
    const char *cart = bench_cart_in(board);
    if (cart) {
        n += snprintf(out + n, sizeof out - (size_t)n, "\"");
        for (const char *c = cart; *c && n < (int)sizeof out - 8; c++)
            if (*c != '"' && *c != '\\' && (unsigned char)*c >= 0x20) out[n++] = *c;
        n += snprintf(out + n, sizeof out - (size_t)n, "\"");
    } else {
        n += snprintf(out + n, sizeof out - (size_t)n, "null");
    }
    n += tvs_json(out + n, sizeof out - (size_t)n);
    snprintf(out + n, sizeof out - (size_t)n, "}");
    return out;
}

/* Each set's switch, selector and locks, as ,"tvs":[...]. */
static int tvs_json(char *out, size_t size) {
    int n = snprintf(out, size, ",\"tvs\":[");
    bool first = true;
    for (int i = 0; i < WC_MAX_TVS; i++) {
        if (!tvs[i]) continue;
        const tv_t *tv = monitor_tv_const(tvs[i]);
        n += snprintf(out + n, size - (size_t)n,
            "%s{\"id\":%d,\"standard\":\"%s\",\"on\":%s,\"input\":\"%s\",\"h_locked\":%s,\"v_locked\":%s,\"color\":%s,\"rows\":%d,\"fields\":%u}",
            first ? "" : ",", i, tv->standard == TV_STD_PAL ? "PAL" : "NTSC", monitor_powered(tvs[i]) ? "true" : "false",
            tv->input == TV_IN_RF ? "antenna" : "video", tv->h_locked ? "true" : "false",
            tv->v_locked ? "true" : "false", tv->color_on ? "true" : "false", tv->rows, (unsigned)tv->field);
        first = false;
    }
    n += snprintf(out + n, size - (size_t)n, "]");
    return n;
}

/* The text screen as text (40 columns), or "" when the screen is not the text screen. */
WC_EXPORT const char *wc_screen_text(void) {
    static char out[4096];
    out[0] = 0;
    if (apple) {
        size_t n = 0;
        for (int row = 0; row < 24 && n + 42 < sizeof out; row++) {
            apple2_text_row(apple, row, out + n);
            n += strlen(out + n);
            out[n++] = '\n';
            out[n] = 0;
        }
        return out;
    }
    if (!board) return out;
    char *t = atari_screen_text(board);
    if (t) { snprintf(out, sizeof out, "%s", t); free(t); }
    return out;
}
