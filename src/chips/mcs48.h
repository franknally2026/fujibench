/* mcs48.h - the Intel MCS-48 single-chip microcomputers: 8048, 8049, 8050 and their ROM-less
 * 8035, 8039, 8040.
 *
 * Written from Intel's MCS-48 Family of Single Chip Microcomputers User's Manual (1980; cited as
 * "UM" with its printed page numbers) and the 1985 Intel Microcontroller Handbook (cited as
 * "HB"), whose 8048AH/8035AHL/8049AH/8039AHL/8050AH/8040AHL data sheet (HB 15-7 to 15-13)
 * gives the parts' memories, pins and A.C. characteristics, and whose chapter 12 repeats UM
 * chapter 2 for the AH parts:
 *   - the parts and their memories (HB 15-7): 8048 1K ROM 64 RAM, 8049 2K/128, 8050 4K/256, the
 *     8035, 8039, 8040 the same RAM and no ROM;
 *   - registers, banks, stack and PSW (UM 2-3 to 2-6): R0-R7 at RAM 0-7, or 24-31 with BS; the
 *     stack at RAM 8-23, two bytes a level, PC0-7 in the even byte, PSW4-7 and PC8-11 in the odd
 *     one; PSW = CY AC F0 BS 1 S2 S1 S0, bit 3 reading 1;
 *   - the instruction set, encodings, bytes and cycles (UM 4-5, 4-9 to 4-36; HB 15-9, 15-10), and
 *     the in-page rules (UM 4-15/4-16 DJNZ, 4-25 MOVP, 4-26 MOVP3, 4-19 JMPP);
 *   - the program memory banks (UM 3-2): PC11 is loaded from the DBF flip-flop (SEL MB0/MB1) only
 *     by JMP and CALL, and is held at 0 in an interrupt routine; incrementing the PC wraps in its
 *     low 11 bits (UM 2-6);
 *   - the per-state table (UM 2-11, "instruction timing diagram") saying in which of S1-S5 of
 *     the first and second cycle each kind of instruction fetches, increments the PC, increments
 *     the timer, reads or writes a port, outputs a RAM address and reads or writes data;
 *   - interrupts (UM 2-7/2-8, HB 12-7/12-8 fig. 12-8): /INT is level triggered, sampled with ALE
 *     in the last cycle of an instruction ("on the 2nd cycle only" of a two-cycle one, HB 12-7),
 *     the CALL to 3 (external) or 7 (timer) follows the instruction, external first; the
 *     interrupt-in-progress flip-flop locks out all further interrupts until RETR, which releases
 *     it at the beginning of its second cycle (UM 2-8); DIS TCNTI clears a pending timer request
 *     (UM 4-15); with the timer interrupt disabled an overflow only sets TF (UM 2-7 note 3);
 *   - the timer/counter (UM 2-8/2-9, HB 12-9): ALE through a /32 prescaler cleared by STRT T;
 *     the counter counts high-to-low transitions of T1, which "later MCS-48 devices" (the AH
 *     parts) sample in state 4 (HB 12-9); overflow FF->00 sets TF (cleared by JTF and reset) and
 *     requests the timer interrupt; the count is not cleared by reset (UM 2-8);
 *   - reset (UM 2-12, HB 12-10): PC, SP, register and memory bank, BUS floating, ports 1 and 2
 *     to input (all ones, weakly pulled up), interrupts disabled, timer stopped, TF, F0, F1
 *     cleared, CLK off T0; "ALE and PSEN (if EA = 1) are active while in Reset" (HB 12-10);
 *   - single step (UM 2-12/2-13): with /SS low the chip stops at the fetch of the next
 *     instruction with ALE high and the address on BUS and P20-P23, until /SS rises;
 *   - external program memory (UM 3-1/3-2): fetches from addresses at or beyond the internal ROM
 *     (all of them on the ROM-less parts, or with EA high) put PC0-7 on BUS and PC8-11 on P20-P23,
 *     ALE latches the low byte, /PSEN reads the instruction; port 2's I/O data is restored and is
 *     always present at the rising edge of ALE (UM 3-2);
 *   - external data memory and the BUS strobes (UM 2-5, 3-4, 4-28): MOVX puts R0/R1 on BUS at ALE
 *     and reads under /RD or writes under /WR; INS A,BUS pulses /RD, OUTL BUS,A pulses /WR and
 *     latches BUS; any other use of BUS destroys that latch;
 *   - the quasi-bidirectional ports (UM 2-4/2-5): a 1 is a weak pull-up (about 50 kohm), a strong
 *     pull-up is switched in for about 500 ns (one state at 6 MHz) when a 1 is written, a 0 is a
 *     strong pull-down; inputs read the pins;
 *   - the 8243 expander strobe PROG with the opcode/port nibble and the data on P20-P23 (UM 3-6,
 *     UM 2-11 MOVD/ANLD/ORLD rows);
 *   - CLK = XTAL/3 on T0 after ENT0 CLK, until reset (UM 2-10, 4-16).
 *
 * The chip is driven one state (three oscillator periods) at a time: mcs48_state ends the state
 * under way, doing what UM 2-11 puts in it, with the levels the board presents in the in_* fields
 * as they stand at that moment. What the chip puts on its pins at any oscillator half-period of
 * the cycle comes from mcs48_pins, from the A.C. characteristics of HB 15-13 in units of the
 * oscillator period t (tCY = 15t). With the falling edge of ALE at 10.5t into the cycle (S1
 * starting at 0):
 *   ALE      high 7t-10.5t (tLL 3.5t; tCA1 t after /RD,/WR rise; tCA2 4t after /PSEN rises);
 *   /PSEN    low 12t-18t, i.e. S5 and S1 of the next cycle (tLAFC2 1.5t, tCC2 6t);
 *   /RD,/WR  low 13.5t-21t, i.e. into S2 of the next cycle (tLAFC1 3t, tCC1 7.5t);
 *   PROG     low 10.5t-21t (tPP 10.5t, tCA1 t);
 *   BUS      the address 7t-11.5t (from ALE rising; tLA t; floating 0.5t before /PSEN, 2t before
 *            /RD,/WR: tAFC2, tAFC1), write data 14.5t-22t (tDW 6.5t, tWD t);
 *   P20-P23  the fetch address from 7.5t to the end of /PSEN (I/O data at ALE rising, tLP 0.5t);
 *            the expander's opcode/port 6t-14.5t (tPC 4t) and data 14.5t-22.5t (tPD 1.5t);
 *   T0       CLK high in the middle period of each state (UM 2-10 figure).
 * The data on BUS is taken at the trailing edge of /PSEN or /RD (UM 2-5, 3-1): at the end of S1
 * or S2, which are state boundaries.
 *
 * Where the manuals disagree: MOV @Rr,A takes one cycle as UM 4-5 and the 1985 revision of its
 * page (HB chapter 14, PDF p. 519) have it; UM 4-24 still calls it "a 2-cycle instruction".
 *
 * Where the manuals say nothing, the model says so here:
 *   - the 26 op codes the manuals do not list (01 06 0B 22 33 38 3B 63 66 73 82 87 8B 9B A2 A6
 *     B7 C0 C1 C2 C3 D6 E0 E1 E2 F3) take one cycle and do nothing (counted in `undefined`);
 *   - the interrupt CALL takes two cycles like CALL; the opcode fetched in the cycle the
 *     interrupt is recognized in is thrown away (the PC is not incremented), the first cycle of
 *     the CALL fetches nothing and the second fetches nothing either: the next fetch is at 3 or 7;
 *   - the ROM-less parts fetch every instruction from outside whatever EA is (UM 3-1 says they
 *     "always operate in the external program memory mode (EA=5V)");
 *   - an instruction's effect on the accumulator, flags and RAM happens at the end of S3 of the
 *     cycle the table gives it in (EXECUTION spans S3-S5 in UM 2-10's instruction cycle); port
 *     writes at the end of S5 (C1) or S4 (C2) as the table gives them; the timer, the counter's
 *     T1 sample and the interrupt sample are at the end of S4;
 *   - ANL/ORL on P1, P2 and BUS work on the output latch (the port structure of UM 2-4 feeds the
 *     flip-flop back to the ANL/ORL logic), not on the pins;
 *   - INS A,BUS lets BUS go (input mode) and keeps the latch; ANL/ORL BUS drive the latch again;
 *   - RAM holds zeros at power on; the timer register too;
 *   - DA A: a carry out of either addition sets CY; CY is never cleared (UM 4-14 says only
 *     "If an overflow occurs, C is set to one"); AC is not changed.
 * Not done: the 8748's EPROM programming and verify modes (PROG, VDD, EA at 12 V or more), the
 * power-down mode's separate VDD supply for the RAM (the block keeps the RAM while VDD holds and
 * VCC goes; nothing else), and analog levels (the 50 kohm pull-up's rise time). */
#ifndef CHIPS_MCS48_H
#define CHIPS_MCS48_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { MCS48_8048, MCS48_8049, MCS48_8050, MCS48_8035, MCS48_8039, MCS48_8040 } mcs48_type_t;

/* PSW bits (UM 2-6) */
enum { MCS48_CY = 0x80, MCS48_AC = 0x40, MCS48_F0 = 0x20, MCS48_BS = 0x10, MCS48_SP = 0x07 };

/* What the chip does on its bus from S3 of one cycle to S2 of the next. */
enum {
    MCS48_W_NONE,                       /* nothing but ALE (internal fetch, idle cycle) */
    MCS48_W_FETCH,                      /* a program memory read at addr (/PSEN when ext) */
    MCS48_W_ADDR,                       /* no access; the address goes out at ALE when ext */
    MCS48_W_READ,                       /* MOVX A,@R: addr on BUS at ALE, /RD */
    MCS48_W_WRITE,                      /* MOVX @R,A: addr on BUS at ALE, data, /WR */
    MCS48_W_INS,                        /* INS A,BUS: /RD, no address */
    MCS48_W_OUTL,                       /* OUTL BUS,A: /WR with the latched data */
    MCS48_W_EXP,                        /* MOVD/ANLD/ORLD: PROG, the nibbles on P20-P23 */
};

typedef struct {
    uint8_t  kind;
    bool     ext;                       /* FETCH/ADDR: the address is outside the chip */
    uint16_t addr;
    uint8_t  data;                      /* WRITE: the byte; EXP: the data nibble */
    uint8_t  nibble;                    /* EXP: the opcode and port nibble (UM 3-6) */
    bool     exp_read;                  /* EXP: MOVD A,P: P20-P23 let go for the 8243's data */
} mcs48_window_t;

/* The levels on the chip's outputs at one moment. */
typedef struct {
    bool     ale, psen, rd, wr, prog;   /* the pin levels (the strobes are active low) */
    bool     db_out;                    /* BUS driven */
    uint8_t  db;
    uint8_t  p1, p1_strong;             /* port levels; set bits of *_strong driven hard, the */
    uint8_t  p2, p2_strong, p2_off;     /* other 1s are the weak pull-up; p2_off: let go */
    bool     t0_out, t0;                /* T0 as CLK output */
} mcs48_pins_t;

enum { MCS48_SEQ_RESET, MCS48_SEQ_INSN, MCS48_SEQ_INT };

typedef struct mcs48 {
    mcs48_type_t type;
    int      rom_size, ram_size;
    uint8_t  rom[4096];
    uint8_t  ram[256];
    /* registers */
    uint8_t  a, psw;
    uint16_t pc;
    bool     f1, dbf;
    /* ports */
    uint8_t  p1, p2, bus;               /* output latches */
    bool     bus_out;                   /* BUS drives its latch (after OUTL BUS,A) */
    uint8_t  pulse1, pulse2;            /* bits getting the strong pull-up this state */
    int      pulse_states;
    bool     clk_out;                   /* ENT0 CLK */
    /* timer/counter */
    uint8_t  t;
    int      prescale;                  /* ALEs since STRT T, 0-31 */
    int      tmode;                     /* 0 stopped, 1 timer, 2 counter */
    bool     tf, tirq, tcnti_en, t1_was;
    /* interrupts */
    bool     int_en, in_progress, int_next;
    uint16_t vector;
    /* what the board presents on the pins, set before each mcs48_state */
    uint8_t  in_db, in_p1, in_p2;
    bool     in_t0, in_t1, in_int_low, in_ea, in_ss_low, in_reset_low;
    /* sequencer */
    int      st;                        /* the state under way: 0-4 for S1-S5 */
    int      cyc;                       /* the cycle of the instruction: 0 or 1 */
    int      seq;
    bool     released;                  /* /RESET seen high: the next cycle starts at PC */
    bool     stopped;                   /* single step: held in S4 with ALE high */
    uint8_t  op, operand;
    uint16_t operand_addr;
    bool     cond;
    uint16_t ret;                       /* RET/RETR: what was popped */
    uint8_t  ret_psw;
    mcs48_window_t win, old;            /* the bus window (from S3) and the one before it */
    /* counts */
    uint64_t cycles, instructions, undefined;
} mcs48_t;

/* Power on: the part's memories sized, RAM and registers cleared, held in reset until
 * in_reset_low is seen false. */
void mcs48_init(mcs48_t *m, mcs48_type_t type);
/* The part from its number ("8048", "8049", "8050", "8035", "8039", "8040", with or without
 * the AH/AHL suffix); false for anything else. */
bool mcs48_type_from_name(const char *name, mcs48_type_t *type);
const char *mcs48_type_name(mcs48_type_t type);
int  mcs48_rom_size(mcs48_type_t type);
int  mcs48_ram_size(mcs48_type_t type);
/* The mask ROM's contents: exactly the part's ROM size. false for any other length or a
 * ROM-less part. */
bool mcs48_load_rom(mcs48_t *m, const uint8_t *rom, size_t len);
/* Ends the state under way (S1-S5) and moves to the next. */
void mcs48_state(mcs48_t *m);
/* Five states. */
void mcs48_cycle(mcs48_t *m);
/* The chip's outputs h oscillator half-periods into the state under way (0-5). */
void mcs48_pins(const mcs48_t *m, int h, mcs48_pins_t *o);

/* For tests and instruments. */
uint8_t mcs48_psw(const mcs48_t *m);              /* as MOV A,PSW reads it */
uint8_t mcs48_reg(const mcs48_t *m, int r);       /* R0-R7 of the selected bank */
int     mcs48_op_cycles(uint8_t op);              /* UM 4-5; 1 for an undefined op code */
int     mcs48_op_bytes(uint8_t op);
bool    mcs48_op_defined(uint8_t op);
/* Whether the instruction under way is at its first state (S1 of its first cycle). */
bool    mcs48_at_insn_start(const mcs48_t *m);

#endif
