/* tv.h - a television set.
 *
 * The set takes what a real one takes: radio on its antenna input, or composite video on
 * its monitor input. It knows nothing about what is sending. The RF input goes through the
 * coax and switch box (loss, reflections, noise, interference), the tuner (channel and fine
 * tuning), the IF filter and sound trap, and the envelope detector with AGC. The video then
 * meets the set's own circuits: sync separator, horizontal flywheel oscillator, vertical
 * oscillator with a hold control, a burst-locked color oscillator with a color killer, and
 * the chroma demodulators. The picture is drawn where the set's own deflection puts the
 * beam, so a signal the set was not built for rolls, tears or loses color.
 *
 * Two sets exist: an NTSC-M set (525 lines, 60 Hz, 3.58 MHz color, 4.5 MHz sound) and a
 * PAL-B/G set (625 lines, 50 Hz, 4.43 MHz color with the alternating-line switch and a
 * one-line chroma delay line, 5.5 MHz sound).
 *
 * The sound: an intercarrier set takes the sound carrier from the IF beside the trap, refers it
 * to the picture carrier (so fine tuning moves picture and sound together and the sound stays
 * put), limits it and detects its frequency, then de-emphasizes it (75 us NTSC, 50 us PAL). The
 * detector's output is the set's sound, in volts at the speaker, 1 V at the standard's peak
 * deviation (25 kHz NTSC-M, 50 kHz PAL-B/G), at tv->aud_rate samples a second (the set's sample
 * rate over 320, NTSC, or 400, PAL). Without a carrier the limiter works on noise and the set
 * hisses. The composite input has no sound. */
#ifndef A800_TV_H
#define A800_TV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rf.h"

#define TV_W 768      /* picture width in pixels */
#define TV_H 288      /* rows in the image buffer; the set uses the first tv->rows */

enum { TV_IN_RF = 0, TV_IN_MONITOR = 1 };
enum { TV_TERM_MATCHED = 0, TV_TERM_BALUN = 1, TV_TERM_TWINLEAD = 2 };
enum { TV_STD_NTSC = 0, TV_STD_PAL = 1 };

typedef struct tv_s {
    /* Front-panel and back-panel controls */
    int   input;          /* TV_IN_RF or TV_IN_MONITOR */
    double channel_hz;    /* picture carrier of the channel the tuner is set to */
    float fine_tune;      /* MHz off the channel's picture carrier, -2..2 */
    float v_hold;         /* -1..1 */
    float h_hold;         /* -1..1 */
    float brightness;     /* -0.5..0.5 */
    float contrast;       /* 0.3..2 */
    float color;          /* 0..2 */
    float tint;           /* degrees, -60..60 (NTSC sets only) */

    /* RF path */
    float mod_dbm;        /* level arriving from a full-strength source */
    float cable_m;        /* RG-59 from the source to the switch box */
    int   termination;    /* how the far end of the coax is matched */
    float atten_db;       /* extra loss (bad switch box, splitter, pad) */
    float interference;   /* 0..1 impulse noise from nearby electrical gear */

    /* Readouts (what the set is doing) */
    bool  h_locked, v_locked, color_on;
    float snr_db, agc_db, burst_ire, ghost_us, ghost_pct, h_freq, v_freq;
    int   standard;       /* TV_STD_*: which set this is */
    int   rows;           /* visible rows: 240 (NTSC) or 288 (PAL) */

    /* ---- internal state ---- */
    double fs, fsc, h_free, kx, sound_hz;
    float setup, v_off, field_lines;
    uint64_t n;                         /* samples processed */
    /* The resampler and the front end take the input one sample at a time and work in blocks
     * counted from the start of the stream, so what the set shows and plays depends only on the
     * samples, never on how the cable hands them over. */
    rf_iq_t in_win[4];                  /* the last four input samples (radio) */
    float cv_win[4];                    /* the last four input samples (composite) */
    double in_frac;                     /* where the next output sample lies after in_win[1] */
    float z_i[256], z_q[256]; int z_fill;   /* resampled radio waiting for a whole front-end block */
    /* sound */
    rf_iq_t pic_lp;                     /* the picture carrier, the intercarrier detector's reference */
    rf_iq_t snd_lp, snd_prev;           /* the sound IF's second stage; the last carrier the detector saw */
    uint32_t snd_k;                     /* samples since the stream began, mod the detector's step */
    float snd_de, snd_acc; int snd_nacc;    /* de-emphasis, and the sum toward the next output sample */
    double aud_rate;                    /* output samples a second */
    float aud[8192]; uint64_t aud_wr;   /* the set's sound: aud[i % 8192] for i < aud_wr */
    float mix_c, mix_s, trap_c, trap_s;
    float eh_i[1024], eh_q[1024];       /* tuner output kept for the coax reflection */
    rf_iq_t trap_lp;
    float tint_c, tint_s, tint_for; bool tint_set;
    float if_i[128 + 4], if_q[128 + 4]; unsigned if_pos;   /* +4: the filter reads whole vectors */
    float vbuf[3];                      /* composite history for the Y/C split */
    float lp1, lp2;                     /* video bandwidth */
    float agc_pk, agc_es, agc_line_pk;
    int   agc_ctr, agc_reject;
    int   impulse_left; float impulse_amp;
    float sync_lp; bool sync_state;
    double sync_start; int sync_width;
    double h_count, h_period_adj;       /* horizontal oscillator */
    int   h_good_edges;
    double v_count, v_line; float v_int; bool v_trig_armed;
    int   v_sync_fields;
    float th_c, th_s, th_inc_c, th_inc_s; double th_inc_err;
    float su, sv; int burst_n;
    float u1, u2, w1, w2;
    float burst_avg, burst_coh;
    float pal_sw; int pal_miss;         /* PAL switch flip-flop and its ident counter */
    float *cdl; unsigned cdl_pos;       /* PAL chroma delay line */
    int   row; bool row_live;
    int   row_x;                        /* the next pixel the beam reaches on its row */
    uint32_t rng;
    uint32_t rowfield[TV_H];
    uint32_t field;
    uint32_t *img;
    /* Figures of the sample path that follow from kx alone, worked out once by tv_init exactly as
     * tv_sample would work them out on every sample, and the chroma gain of the last pixel with
     * the burst level and knobs it was worked out for. */
    float kf_sync_lp, kf_v_int, kf_chroma_lp, kf_sync_min, kf_sync_max, kf_x0, kf_agc;
    int   kh_burst0, kh_burst1, kh_burst_end, kh_flyback;
    bool  kx_unit;                      /* kx is exactly 1 (NTSC): dividing by it changes nothing */
    uint32_t chroma_k_for[4]; float chroma_k; bool chroma_k_set;
} tv_t;

void tv_init(tv_t *tv, int standard);
void tv_free(tv_t *tv);

/* Radio arriving at the antenna input: `n` complex samples at `fs` Hz centered on `center_hz`. */
void tv_rf_in(tv_t *tv, const rf_iq_t *iq, size_t n, double fs, double center_hz);

/* Composite video arriving at the monitor input: `n` samples in IRE at `fs` Hz. */
void tv_composite_in(tv_t *tv, const float *v, size_t n, double fs);

/* Run the set for `seconds` with nothing connected to the selected input. */
void tv_run_dead(tv_t *tv, double seconds);

/* Save states (graph/state.h): the set's whole state, its controls, its oscillators and filters,
 * its delay line and the picture on its screen. */
struct state_out;
struct state_in;
void tv_save(const tv_t *tv, struct state_out *o);
/* False (in->why says why) when the state is of the other standard or damaged. */
bool tv_load(tv_t *tv, struct state_in *in);

const uint32_t *tv_image(const tv_t *tv);

#endif
