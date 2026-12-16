/* atari1050_test.c - the Atari 1050 block at its SIO jack and its power jack, running the drive's
 * own firmware.
 *
 * A host in the test stands where the computer would be: it grounds the jack, puts +5 V on pin 10
 * and bit-bangs SIO command frames at 19200 baud on COMMAND and DATA OUT, and decodes what the
 * drive sends back on DATA IN. The drive is powered by the Atari 9 V AC adapter block on J13.
 *
 * The firmware is not in fujibench: A800HW_1050_ROM names the 4096 byte ROM image file (a real 1050
 * ROM, e.g. rev. K or L). Without it the firmware checks report "not run". The diskettes are
 * made here: an SD and an ED image with every sector's bytes a pattern of its number, laid down
 * by the block as a 1050 would have written them.
 *
 * What is checked without a ROM: ports and families, parameters, an empty U10 socket gives no
 * answer, no power gives no answer. With a ROM: the power-up self test homes the head to track
 * 0 and stops the motor; STATUS ($53) is answered with ACK, COMPLETE, four bytes and a good
 * checksum; sectors read from SD and ED disks match the image; a written sector reads back and
 * lands in the image; a write-protected disk refuses the write; no disk gives an error;
 * unplugging the adapter silences the drive. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "blocks/atari1050/atari1050.h"
#include "blocks/atari_9vac/atari_9vac.h"
#include "diskimage/atr.h"
#include "links/ac_power_9v.h"

static int fails, checks;
#define CHECK(c, what) do { checks++; if (!(c)) { printf("FAIL: %s\n", what); fails++; } } while (0)

/* ---- the host ---- */

#define BIT_PS ((ps_t)(1e12 / 19200.0))
#define HOST_PS ((ps_t)1000000)            /* the host looks at its pins every 1 us */

typedef struct {
    block_t blk;
    port_t  sio;
    /* sending */
    uint8_t tx[300];
    int     ntx, itx;
    ps_t    tx_at;                         /* when the current byte's start bit began, 0 = idle */
    ps_t    next_byte_at;
    bool    cmd_low;
    ps_t    cmd_release_at;
    int     data_out;                      /* level on DATA OUT */
    /* receiving */
    uint8_t rx[400];
    int     nrx;
    int     rx_bit;                        /* -1 idle, 0 start .. 9 stop */
    ps_t    rx_next;
    uint8_t rx_shift;
    int     last_in;
} host_t;

static int din(const host_t *h) {
    drive_t v = h->sio.in[SIO_DATA_IN];
    return DRV_STRENGTH(v) == S_Z ? 1 : DRV_LEVEL(v);
}

static ps_t host_step(block_t *b) {
    host_t *h = b->self;
    ps_t now = b->now;
    /* send */
    if (h->itx < h->ntx && !h->tx_at && now >= h->next_byte_at) h->tx_at = now;
    if (h->tx_at) {
        int bit = (int)((now - h->tx_at) / BIT_PS);
        if (bit == 0) h->data_out = 0;
        else if (bit <= 8) h->data_out = (h->tx[h->itx] >> (bit - 1)) & 1;
        else h->data_out = 1;
        if (bit >= 10) {
            h->tx_at = 0;
            h->itx++;
            h->next_byte_at = now;
            if (h->itx == h->ntx && h->cmd_low) h->cmd_release_at = now + 600000000ull;   /* 600 us */
        }
    }
    if (h->cmd_low && h->cmd_release_at && now >= h->cmd_release_at) { h->cmd_low = false; h->cmd_release_at = 0; }
    /* receive */
    int in = din(h);
    if (h->rx_bit < 0) {
        if (h->last_in && !in) { h->rx_bit = 0; h->rx_next = now + BIT_PS + BIT_PS / 2; h->rx_shift = 0; }
    } else if (now >= h->rx_next) {
        if (h->rx_bit < 8) { h->rx_shift |= (uint8_t)(in << h->rx_bit); h->rx_bit++; h->rx_next += BIT_PS; }
        else { if (h->nrx < (int)sizeof h->rx) h->rx[h->nrx++] = h->rx_shift; h->rx_bit = -1; }
    }
    h->last_in = in;
    port_t *p = &h->sio;
    for (int pin = 1; pin <= SIO_PINS; pin++) p->out[pin] = DRV_Z;
    p->out[SIO_GND_A] = p->out[SIO_GND_B] = DRIVE(S_SUPPLY, 0);
    p->out[SIO_READY] = DRIVE(S_STRONG, 1);
    p->out[SIO_COMMAND] = DRIVE(S_STRONG, h->cmd_low ? 0 : 1);
    p->out[SIO_DATA_OUT] = DRIVE(S_STRONG, h->data_out);
    return now + HOST_PS;
}

static const block_class_t HOST = { .type = "sio-host", .title = "a test SIO host", .step = host_step };

static graph_t g;
static host_t H;
static block_t *D, *X;

static void run_us(double us) { graph_run(&g, g.now + (ps_t)(us * 1e6)); }

static uint8_t sum(const uint8_t *b, int n) {
    unsigned s = 0;
    for (int i = 0; i < n; i++) { s += b[i]; s = (s & 0xFF) + (s >> 8); }
    return (uint8_t)s;
}

static void send(const uint8_t *b, int n, bool command) {
    memcpy(H.tx, b, (size_t)n);
    H.ntx = n; H.itx = 0; H.tx_at = 0;
    if (command) { H.cmd_low = true; H.cmd_release_at = 0; H.next_byte_at = g.now + 1000000000ull; }   /* 1 ms */
    else H.next_byte_at = g.now;
}

/* Waits up to max_ms for n received bytes. */
static bool wait_rx(int n, double max_ms) {
    for (double t = 0; t < max_ms * 1000; t += 200) {
        if (H.nrx >= n && H.rx_bit < 0) return true;
        run_us(200);
    }
    return H.nrx >= n;
}

/* A command frame; returns the bytes the drive sent (ACK, COMPLETE, data, checksum) in H.rx. For a
 * write (wdata != NULL) the 128 data bytes and their checksum go after the ACK. */
static int sio(uint8_t cmd, int aux, const uint8_t *wdata, int dlen, double max_ms) {
    uint8_t f[5] = { 0x31, cmd, (uint8_t)aux, (uint8_t)(aux >> 8), 0 };
    f[4] = sum(f, 4);
    H.nrx = 0;
    send(f, 5, true);
    if (!wait_rx(1, 100)) { run_us(5000); return 0; }
    if (wdata && H.rx[0] == 'A') {
        uint8_t buf[300];
        memcpy(buf, wdata, (size_t)dlen);
        buf[dlen] = sum(wdata, dlen);
        run_us(1500);
        send(buf, dlen + 1, false);
        if (!wait_rx(2, 100)) return H.nrx;
    }
    int want = wdata ? 3 : 2;
    wait_rx(want, max_ms);
    if (!wdata && H.nrx >= 2 && (H.rx[1] == 'C' || H.rx[1] == 'E') && dlen > 0) wait_rx(2 + dlen + 1, 200);
    run_us(2000);
    return H.nrx;
}

static bool read_sector(int n, uint8_t *out) {
    int got = sio(0x52, n, NULL, 128, 3000);
    if (got < 2 + 129 || H.rx[0] != 'A' || H.rx[1] != 'C') {
        printf("  read %d: %d bytes back, first %02X %02X\n", n, got, got > 0 ? H.rx[0] : 0, got > 1 ? H.rx[1] : 0);
        return false;
    }
    if (sum(H.rx + 2, 128) != H.rx[130]) return false;
    memcpy(out, H.rx + 2, 128);
    return true;
}

static void pattern(uint8_t *b, int sec) {
    for (int i = 0; i < 128; i++) b[i] = (uint8_t)(sec * 7 + i * 13 + (sec >> 8));
}

static uint8_t *make_atr(int nsec, size_t *len) {
    atr_image_t img;
    if (!atr_new(&img, nsec, 128)) return NULL;
    for (int s = 1; s <= nsec; s++) pattern(atr_sector(&img, s), s);
    *len = atr_save(&img, NULL, 0);
    uint8_t *out = malloc(*len);
    atr_save(&img, out, *len);
    atr_free(&img);
    return out;
}

static uint8_t *read_file(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = n > 0 ? malloc((size_t)n) : NULL;
    if (b && fread(b, 1, (size_t)n, f) != (size_t)n) { free(b); b = NULL; }
    fclose(f);
    *len = b ? (size_t)n : 0;
    return b;
}

/* After a diskette change: the hand's time, then until the drive answers STATUS again. */
static void answering(const char *what) {
    double t = (double)g.now * 1e-12;
    run_us(200000);
    for (int i = 0; i < 50 && sio(0x53, 0, NULL, 4, 500) < 7; i++) run_us(100000);
    printf("  %s: answering after %.2f s\n", what, (double)g.now * 1e-12 - t);
}

static bool reads_back(int nsec, const int *secs, int nsecs, const char *what) {
    bool all = true;
    for (int i = 0; i < nsecs; i++) {
        uint8_t got[128], want[128];
        pattern(want, secs[i]);
        bool ok = read_sector(secs[i], got) && !memcmp(got, want, 128);
        if (!ok) printf("  %s: sector %d of %d did not read back\n", what, secs[i], nsec);
        all = all && ok;
    }
    return all;
}

int main(void) {
    clock_t t0 = clock();
    graph_init(&g);
    D = ATARI1050_BLOCK.create();
    X = atari_9vac_create();
    H.blk.cls = &HOST; H.blk.self = &H; H.blk.ports = &H.sio; H.blk.nports = 1;
    snprintf(H.blk.name, sizeof H.blk.name, "host");
    port_init_wires(&H.sio, &H.blk, "SIO", SIO_FAMILY, SIO_PINS);
    H.rx_bit = -1; H.last_in = 1; H.data_out = 1;
    CHECK(D && X, "made");
    CHECK(D->nports == 3 && !strcmp(D->ports[0].family, SIO_FAMILY) && !strcmp(D->ports[1].family, SIO_FAMILY) &&
          !strcmp(D->ports[2].family, AC9V_FAMILY), "two SIO jacks and the 9 V AC jack");
    graph_add(&g, D); graph_add(&g, X); graph_add(&g, &H.blk);
    CHECK(link_refusal(&D->ports[A1050_J13], &H.sio) != NULL, "the SIO plug does not go in the power jack");
    CHECK(graph_link(&g, &H.sio, &D->ports[A1050_SIO_IN]) != NULL, "the host's cable in SIO IN");
    CHECK(block_set(D, "drive", "5") != NULL && block_set(D, "drive", "1") == NULL, "S2 sets 1..4");
    CHECK(block_set(D, "rom", "/nonexistent/rom") != NULL, "a ROM file that is not there is refused");

    /* no power: nothing answers */
    run_us(100000);
    CHECK(!atari1050_powered(D) && sio(0x53, 0, NULL, 4, 200) == 0, "unpowered (no adapter): no answer");

    /* powered with an empty U10 socket: the 6507 runs on a floating bus, nothing answers */
    CHECK(graph_link(&g, block_port(X, "PLUG"), &D->ports[A1050_J13]) != NULL, "the adapter in J13");
    run_us(300000);
    CHECK(atari1050_powered(D), "the adapter powers the drive");
    CHECK(sio(0x53, 0, NULL, 4, 200) == 0, "an empty ROM socket: no answer");

    const char *rom_path = getenv("A800HW_1050_ROM");
    size_t rom_len = 0;
    uint8_t *rom = rom_path ? read_file(rom_path, &rom_len) : NULL;
    if (!rom || rom_len != 4096) {
        printf("atari1050: %d checks, %d failed; firmware checks not run (A800HW_1050_ROM %s)\n", checks, fails,
               rom_path ? "is no 4096 byte file" : "unset");
        return fails ? 1 : 0;
    }
    char msg[200];
    CHECK(block_set(D, "rom", rom_path) == NULL, "the ROM image goes in U10");
    free(rom);

    /* power cycle with the ROM fitted: the self test homes the head */
    block_set(D, "power", "off");
    run_us(1000);
    block_set(D, "power", "on");
    bool spun = false;
    for (int i = 0; i < 40; i++) { run_us(100000); spun = spun || atari1050_motor(D); }
    char line[300];
    atari1050_report(D, line, sizeof line);
    printf("  after power up: %s\n", line);
    CHECK(atari1050_halftrack(D) == 0, "power up: the head homed to track 0");
    CHECK(!atari1050_motor(D), "power up: the motor is off again (no hard failure)");

    /* STATUS */
    int n = sio(0x53, 0, NULL, 4, 500);
    printf("  status: %d bytes:", n);
    for (int i = 0; i < n; i++) printf(" %02X", H.rx[i]);
    printf("\n");
    CHECK(n >= 7 && H.rx[0] == 'A' && H.rx[1] == 'C' && sum(H.rx + 2, 4) == H.rx[6], "STATUS: ACK, COMPLETE, 4 bytes, checksum");

    /* no disk: a read fails */
    n = sio(0x52, 1, NULL, 128, 3000);
    CHECK(n >= 2 && H.rx[0] == 'A' && H.rx[1] == 'E', "no diskette: read sector 1 gives ERROR");

    /* SD */
    size_t len;
    uint8_t *sd = make_atr(720, &len);
    CHECK(atari1050_insert(D, sd, len, "sd", false, msg, sizeof msg), "an SD image goes in");
    answering("SD in");
    static const int sd_secs[] = { 1, 2, 18, 19, 360, 719, 720 };
    CHECK(reads_back(720, sd_secs, 7, "SD"), "SD: sectors read back");
    atari1050_report(D, line, sizeof line);
    printf("  after SD reads: %s\n", line);

    /* the head side part by part (slow: only with A800HW_1050_ANALOG set) */
    if (getenv("A800HW_1050_ANALOG")) {
        clock_t ta = clock();
        CHECK(block_set(D, "read_chain", "analog") == NULL, "read_chain analog: the TM50-1 and the read chain are built");
        CHECK(reads_back(720, (const int[]){ 720 }, 1, "SD, analog read chain"), "SD, analog read chain: sector 720 reads back");
        atari1050_report(D, line, sizeof line);
        printf("  analog: %s (%.0f s CPU)\n", line, (double)(clock() - ta) / CLOCKS_PER_SEC);
        CHECK(block_set(D, "read_chain", "behavioural") == NULL, "read_chain back to behavioural");
        CHECK(reads_back(720, (const int[]){ 720, 1 }, 2, "SD, back on the fast path"), "SD: back on the fast path, sectors read back");
    } else {
        printf("  analog read chain check not run (set A800HW_1050_ANALOG=1; some minutes)\n");
    }

    /* write a sector, read it back, and find it in the image */
    uint8_t w[128];
    for (int i = 0; i < 128; i++) w[i] = (uint8_t)(0xA5 ^ i);
    n = sio(0x57, 100, w, 128, 3000);
    printf("  write: %d bytes:", n);
    for (int i = 0; i < n; i++) printf(" %02X", H.rx[i]);
    printf("\n");
    CHECK(n >= 3 && H.rx[0] == 'A' && H.rx[1] == 'A' && H.rx[2] == 'C', "SD: write sector 100: ACK, ACK, COMPLETE");
    uint8_t r[128];
    CHECK(read_sector(100, r) && !memcmp(r, w, 128), "SD: sector 100 reads back as written");
    CHECK(reads_back(720, (const int[]){ 99, 101 }, 2, "SD neighbours"), "SD: its neighbours are untouched");
    uint8_t *img = atari1050_image(D, &len);
    CHECK(img && len == 16 + 720 * 128 && !memcmp(img + 16 + 99 * 128, w, 128), "SD: the image has the written sector");
    free(img);
    free(sd);

    /* write protect */
    sd = make_atr(720, &len);
    CHECK(atari1050_insert(D, sd, len, "sd-wp", true, msg, sizeof msg), "a write-protected SD image goes in");
    answering("write-protected SD in");
    n = sio(0x57, 100, w, 128, 8000);
    printf("  write protected write: %d bytes:", n);
    for (int i = 0; i < n; i++) printf(" %02X", H.rx[i]);
    printf("\n");
    CHECK(n >= 3 && H.rx[n - 1] == 'E', "write protected: the write ends in ERROR");
    CHECK(read_sector(100, r) && (pattern(w, 100), !memcmp(r, w, 128)), "write protected: sector 100 unchanged");
    free(sd);

    /* ED */
    uint8_t *ed = make_atr(1040, &len);
    CHECK(atari1050_insert(D, ed, len, "ed", false, msg, sizeof msg), "an ED image goes in");
    answering("ED in");
    static const int ed_secs[] = { 1, 26, 27, 720, 721, 1040 };
    CHECK(reads_back(1040, ed_secs, 6, "ED"), "ED: sectors read back");
    n = sio(0x53, 0, NULL, 4, 500);
    CHECK(n >= 7 && (H.rx[2] & 0x80), "ED: STATUS reports enhanced density (bit 7)");
    free(ed);

    /* the lever up: the FDC is not ready, the read fails */
    CHECK(block_set(D, "lever", "up") == NULL, "lever up");
    run_us(100000);
    n = sio(0x52, 1, NULL, 128, 4000);
    CHECK(n >= 2 && H.rx[0] == 'A' && H.rx[1] == 'E', "lever up: read sector 1 gives ERROR");
    block_set(D, "lever", "down");

    /* a double density disk (256 byte sectors, as an XF551 writes it): a stock 1050 cannot read it */
    {
        atr_image_t dd;
        CHECK(atr_new(&dd, 720, 256), "a DD image");
        size_t dlen = atr_save(&dd, NULL, 0);
        uint8_t *db = malloc(dlen);
        atr_save(&dd, db, dlen);
        atr_free(&dd);
        CHECK(atari1050_insert(D, db, dlen, "dd", false, msg, sizeof msg), "a DD image goes in");
        free(db);
        answering("DD in");
        n = sio(0x52, 4, NULL, 128, 8000);
        CHECK(n >= 2 && H.rx[0] == 'A' && H.rx[1] == 'E', "DD: read sector 4 gives ERROR");
    }

    /* unplugged: silence */
    graph_unlink(&g, &D->ports[A1050_J13]);
    run_us(1000);
    CHECK(!atari1050_powered(D) && sio(0x53, 0, NULL, 4, 200) == 0, "adapter pulled: no answer");

    printf("atari1050: %d checks, %d failed (%.1f s)\n", checks, fails, (double)(clock() - t0) / CLOCKS_PER_SEC);
    return fails ? 1 : 0;
}
