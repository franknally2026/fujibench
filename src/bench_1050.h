/* bench_1050.h - the Atari 1050 on the command-line bench: the drive block, the Atari 9 V AC
 * adapter on its power jack, and the cable from the computer's SIO jack to the drive's SIO IN
 * (a 1 m SIO cable, the link's model). */
#ifndef BENCH_1050_H
#define BENCH_1050_H

#include <stdbool.h>

#include "blocks/atari800/atari800.h"
#include "sio_cable.h"

/* The drive and its adapter, put on the bench (and plugged together) the first time asked for. */
block_t *bench_1050(void);
bool bench_1050_attached(const atari800_t *a);
/* Cables the drive to the computer, or pulls the cable. A FujiNet on the bench moves to the
 * drive's other jack while the drive's cable is in the computer's. */
void bench_1050_set_attached(atari800_t *a, bool on);
/* Fits the ROM in U10 from a file (4096 bytes). */
bool bench_1050_rom_file(const char *path, char *msg, int msglen);
/* Puts the diskette from an .ATR/.XFD file in the drive; writes the drive's diskette to one. */
bool bench_1050_insert_file(const char *path, char *msg, int msglen);
bool bench_1050_save_file(const char *path, char *msg, int msglen);
sio_cable_t *bench_1050_cable(void);
/* The drive runs on its own for a while, as when it is switched on before the computer (its
 * power-up self test homes the head and checks the ROM and RAM, some 1.5 s). */
void bench_1050_run_alone(double seconds);

#endif
