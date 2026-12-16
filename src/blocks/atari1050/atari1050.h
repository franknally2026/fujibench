/* atari1050.h - the Atari 1050 disk drive as a block.
 *
 * The drive's main board (FA100513) and its Tandon TM50-1 mechanism, run as one closed box
 * (drive1050.h): a 6507 running the drive's own firmware from the ROM in U10, the 6810, the 6532,
 * the WD2793 with its PLL data separator, the stepper drivers and the carriage, the track 00 and
 * write protect sensors, the spindle, and the diskette's magnetic surface under the head. The
 * 1050's firmware is not in fujibench: U10 holds whatever ROM image file the "rom" parameter names
 * (4096 bytes: rev. E to L, or any other), and with none it is an empty socket.
 *
 * Ports:
 *   "SIO IN", "SIO CHAIN"  family atari-sio: J2 and J3, wired in parallel on the board
 *   "J13"                  family atari-9vac: the power jack. The drive runs only while a live
 *                          adapter (atari-9vac-adapter) is plugged in and S1 is on.
 *
 * Parameters (block_set):
 *   rom        path of the 4096 byte ROM image in U10 ("" = the socket empty)
 *   drive      1..4, the drive select switch S2 (read by the firmware as it starts)
 *   power      on/off, the power switch S1
 *   fdc        2793 (as fitted) or 2797 (some boards; only ROM rev. L works with it, HRM 10.15)
 *   vco_hz, rpw_ns, loop_gain   the FDC's PLL adjustments (C36, VR3; wd279x.h); defaults adjusted
 *   rpm        the speed the spindle servo holds (VR2 "ADJ SPD"), default 288
 *   spin_ms    the spindle's spin-up lag (first order), default 250 [?]
 *   step_ms, settle_ms, friction, t00_edge, stop   the carriage as blocks/tm50 has them
 *   head_gain, head_noise   the read signal (1 = a clean head in a healthy read chain)
 *   lever      down/up: the diskette enable lever
 *   wp_tab     on/off: a write protect tab over the diskette's notch
 *
 * Not yet (see a1050_dev/board/NOTES.md): the board at net level (no board table, so no pin
 * faults), the analog read/write chain (rw1050) and spindle servo stepped in the machine, save
 * states. */
#ifndef BLOCKS_ATARI1050_H
#define BLOCKS_ATARI1050_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "graph/block.h"
#include "links/atari_sio.h"

enum { A1050_SIO_IN, A1050_SIO_CHAIN, A1050_J13, A1050_NPORTS };

extern const block_class_t ATARI1050_BLOCK;

/* Puts a diskette in, laid down from an .ATR/.XFD image as a 1050 writes that density (SD 18 x
 * 128 FM, ED 26 x 128 MFM; a DD image as the double density disk it is, which a stock 1050
 * cannot read), and closes the lever. False with a reason when the bytes are no disk image. */
bool atari1050_insert(block_t *b, const uint8_t *img, size_t len, const char *name, bool write_protect,
                      char *msg, int msglen);
void atari1050_eject(block_t *b);
/* The diskette as it is now, read back off its surface, as .ATR bytes (malloc'd); NULL with none
 * or when nothing on it can be read. */
uint8_t *atari1050_image(block_t *b, size_t *len);
/* Fits a ROM image from bytes (4096), or takes it out (NULL). */
bool atari1050_set_rom(block_t *b, const uint8_t *rom, size_t len, char *msg, int msglen);

/* Inspection */
const char *atari1050_disk_name(const block_t *b);
bool     atari1050_powered(const block_t *b);
bool     atari1050_motor(const block_t *b);          /* PA3: the spindle drive is on */
double   atari1050_rpm(const block_t *b);
int      atari1050_halftrack(const block_t *b);
int      atari1050_drive_number(const block_t *b);
uint32_t atari1050_read_pulses(const block_t *b);    /* RAW READ pulses given to the FDC */
uint8_t  atari1050_fdc_status(const block_t *b);
/* One line: head position, motor, rpm, FDC status and track, read pulses. */
void     atari1050_report(const block_t *b, char *out, size_t size);

#endif
