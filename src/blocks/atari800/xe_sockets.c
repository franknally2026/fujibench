/* xe_sockets.c - the XL's and 130XE's socketed chip positions, and pads for leads, as ports.
 *
 * Compiled as part of atari800.c, after atari130xe.c. On the 130XE the MMU (U3), the EMMU (U34),
 * the sixteen DRAMs (U9-U16, U26-U33), the OS ROM (U5) and the BASIC ROM (U4) sit in sockets; on
 * the 800XL the OS ROM (U5) and the BASIC ROM (U4) do. Memory upgrades are
 * boards whose pin headers go into those sockets (links/chip_socket.h). Each of these positions
 * is a port of the computer named after it, of the package's family ("dip-28", "dip-20",
 * "dip-16"), with the socket's pin numbers. A position is in one of three states:
 *   chip   the board's own chip is in the socket (as built); the port is idle
 *   plug   something is plugged into the port: the part is out, and the position's pads carry
 *          whatever the plug drives, both ways, as a cartridge slot's pins do
 *   empty  nothing in it: the chip was pulled (fault "U13:removed") and nothing is plugged in
 * Pulling a plug leaves the socket empty; clearing the position's fault puts the chip back.
 *
 * Pads for leads (links/flying_lead.h): the CPU's R/W, /HALT, PHI2 and /RESET pins, ports "U8.36",
 * "U8.35", "U8.39" and "U8.40". A lead soldered there carries the pad's level to the upgrade.
 *
 * At pin level a plugged position's part is a socket part: its eval exchanges the pads with the
 * ports. On the fast path, when the MMU socket holds a plug and the memory positions (the DRAMs
 * and the EMMU) are either all the board's own chips or all plugs or empty, each machine cycle is
 * made on the sockets' and leads' pins as FREDDIE makes it: /RAS rises (HALT already showing
 * whose cycle it is), the address and the row go out and /RAS falls, then PHI2 rises with the
 * column and /CAS falls if the MMU's /CI lets FREDDIE pass it, with the CPU's data on a write.
 * The selects and the bytes from behind the sockets come back through the pins; with the board's
 * own DRAMs in place, a RAM access that /CI lets through goes to the fast path's copy of them as
 * on a stock machine, and the board's IO chips answer only where the MMU position's /IO (E1) says.
 * Any other mix runs at pin level, where the nets settle it.
 *
 * The ROM positions: U5 is a 28-pin socket wired for a 23128 (/OSCS on pins 20 and 22, +5 V on 1,
 * 27 and 28), so a 27C128 goes straight in; U4 is a 24-pin socket wired for a 2364 (/BASICCS on
 * 20, A12 on 21), so a 2764 needs an adapter board. A chip block in either is a plug like any
 * other. With the board's own MMU decoding (U3 holds its chip, or the machine has no U3 position),
 * the ROM sockets' /CS holes show what the MMU drives for the cycle's address. A chip in a ROM
 * socket answers in its own time: the cycle shows it the address at the start of PHI1 plus the
 * 6502C's address setup, and takes the data at the end of PHI2 less its data setup (xs_time).
 * By default U5 holds the board's own AltirraOS ROM, since there is no XL OS dump on disk
 * (assumption, owner unconfirmed).
 *
 * The board modification wire: a parameter of the computer, "pb6_wire" ("on"/"off"): a wire from
 * the PIA's pin 16 (PB6, which reaches no pad on a stock board) to U34's pin 12 (no net either),
 * as srambo_1's fitting adds. */

enum { XS_CHIP, XS_PLUG, XS_EMPTY };
enum { XK_MMU, XK_EMMU, XK_DRAM, XK_OS, XK_BASIC };

/* The machine's time for the sockets, from its cycle count: the 6502C's address is out 140 ns
 * after PHI1 begins (tADS), and it takes the data 50 ns before PHI2 ends (tDSU). A chip in a
 * socket keeps no clock but this. */
#define XS_TADS_PS 140000ull
#define XS_TDSU_PS 50000ull
static void xs_time(atari800_t *a, bool phi2) {
    ps_t period = (ps_t)(1e12 / (a->pal ? 1773447.0 : ATARI_CPU_HZ) + 0.5);
    if (!a->xs_clock) {                 /* the bench time the machine's cycle count starts from */
        a->xs_clock = true;
        a->xs_t0 = a->blk.now - (a->blk.now < a->sim.cycle * period ? a->blk.now : a->sim.cycle * period);
    }
    ps_t t = a->xs_t0 + a->sim.cycle * period + (phi2 ? period - XS_TDSU_PS : XS_TADS_PS);
    if (t > a->blk.now) a->blk.now = t;
}

/* What the board puts on a socket hole, by the net the pad is on. */
enum {
    XR_NONE, XR_VCC, XR_GND, XR_A0, XR_A11 = XR_A0 + 11, XR_A12, XR_A13, XR_A14, XR_A15,
    XR_PB0, XR_PB7 = XR_PB0 + 7,
    XR_RD4, XR_RD5, XR_REF, XR_MPD, XR_HALT, XR_MHALT, XR_PHI2, XR_CAS, XR_RAS, XR_WE, XR_RW, XR_RST,
    XR_RA0, XR_RA7 = XR_RA0 + 7, XR_D0, XR_D7 = XR_D0 + 7, XR_CASLOW, XR_CASHIGH,
    /* outputs of the MMU and EMMU positions the cycle reads back */
    XR_OS, XR_BASIC, XR_IO, XR_CI, XR_S4, XR_S5, XR_CASMAN, XR_CASBNK, XR_FA14, XR_FA15, XR_PB6W
};

static int xs_role_of_net(const char *n) {
    static const struct { const char *name; int role; } t[] = {
        { "+5A", XR_VCC }, { "GND", XR_GND }, { "R//W", XR_RW }, { "/RST", XR_RST }, { "RD4", XR_RD4 }, { "RD5", XR_RD5 }, { "/REF", XR_REF },
        { "/MPD", XR_MPD }, { "HALT", XR_HALT }, { "MHALT", XR_MHALT }, { "PHI2", XR_PHI2 },
        { "/CAS", XR_CAS }, { "/RAS", XR_RAS }, { "/WE", XR_WE }, { "/CASlow", XR_CASLOW },
        { "/CAShigh", XR_CASHIGH }, { "/OSCS", XR_OS }, { "/BASICCS", XR_BASIC }, { "/OS", XR_OS }, { "/BASIC", XR_BASIC },   /* the 800XL names them /OS, /BASIC */
         { "E1", XR_IO },
        { "/CASINH", XR_CI }, { "S4", XR_S4 }, { "S5", XR_S5 }, { "U34_/CASMAN", XR_CASMAN },
        { "U34_/CASBNK", XR_CASBNK }, { "FA14", XR_FA14 }, { "FA15", XR_FA15 },
    };
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++)
        if (!strcmp(n, t[i].name)) return t[i].role;
    if (n[0] == 'P' && n[1] == 'B' && n[2] >= '0' && n[2] <= '7' && !n[3]) return XR_PB0 + (n[2] - '0');
    if (n[0] == 'R' && n[1] == 'A' && n[2] >= '0' && n[2] <= '7' && !n[3]) return XR_RA0 + (n[2] - '0');
    if (n[0] == 'D' && n[1] >= '0' && n[1] <= '7' && !n[2]) return XR_D0 + (n[1] - '0');
    if (n[0] == 'A' && n[1] >= '0' && n[1] <= '9') {
        int v = n[1] - '0';
        if (n[2] >= '0' && n[2] <= '9' && !n[3]) v = v * 10 + (n[2] - '0');
        else if (n[2]) return XR_NONE;
        if (v <= 15) return XR_A0 + v;
    }
    return XR_NONE;
}

static void xs_eval(net_sim_t *s, sim_part_t *p);
static void xt_setup(atari800_t *a);

static struct xe_socket *xs_of_part(atari800_t *a, int part) {
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].part == part) return &a->xs[i];
    return NULL;
}

/* Called while the 130XE is built, once its other ports are set up: the sockets follow them. */
static void xs_setup(atari800_t *a) {
    typedef struct { const char *ref; int kind, npins; } pos_t;
    static const pos_t xe_pos[] = {
        { "U3", XK_MMU, 20 }, { "U34", XK_EMMU, 20 },
        { "U9", XK_DRAM, 16 }, { "U10", XK_DRAM, 16 }, { "U11", XK_DRAM, 16 }, { "U12", XK_DRAM, 16 },
        { "U13", XK_DRAM, 16 }, { "U14", XK_DRAM, 16 }, { "U15", XK_DRAM, 16 }, { "U16", XK_DRAM, 16 },
        { "U26", XK_DRAM, 16 }, { "U27", XK_DRAM, 16 }, { "U28", XK_DRAM, 16 }, { "U29", XK_DRAM, 16 },
        { "U30", XK_DRAM, 16 }, { "U31", XK_DRAM, 16 }, { "U32", XK_DRAM, 16 }, { "U33", XK_DRAM, 16 },
        { "U5", XK_OS, 28 }, { "U4", XK_BASIC, 24 },
    };
    static const pos_t xl_pos[] = { { "U5", XK_OS, 28 }, { "U4", XK_BASIC, 24 } };
    const pos_t *pos = a->xe ? xe_pos : xl_pos;
    int npos = a->xe ? (int)(sizeof xe_pos / sizeof xe_pos[0]) : (int)(sizeof xl_pos / sizeof xl_pos[0]);
    net_sim_t *s = &a->sim;
    a->xs_learn = true;
    for (int i = 0; i < npos && a->nxs < XS_MAX; i++) {
        int part = net_sim_find_part(s, pos[i].ref);
        if (part < 0) continue;
        struct xe_socket *x = &a->xs[a->nxs];
        const part_meta_t *meta = xl_find_meta(a, pos[i].ref);
        x->part = part;
        x->stock = meta ? meta->type : NULL;
        x->kind = pos[i].kind;
        x->npins = pos[i].npins;
        x->state = XS_CHIP;
        for (int n = 0; n <= XS_PINS; n++) { x->pin[n] = -1; x->role[n] = XR_NONE; }
        for (int n = 1; n <= x->npins; n++) {
            int pin = part_pin(&s->parts[part], n);
            x->pin[n] = pin;
            int net = pin >= 0 ? s->pins[pin].net : -1;
            x->role[n] = net >= 0 ? xs_role_of_net(s->bd->nets[net]) : XR_NONE;
        }
        if (!strcmp(pos[i].ref, "U34")) x->role[12] = XR_PB6W;
        /* the socket part's pins: every hole both ways, supplies as supplies */
        char *list = x->pins_list;
        list[0] = 0;
        for (int n = 1; n <= x->npins; n++) {
            char tok[16];
            if (x->role[n] == XR_VCC || x->role[n] == XR_GND)
                snprintf(tok, sizeof tok, "%s%s:P", n > 1 ? " " : "", x->role[n] == XR_GND ? "GND" : "VCC");
            else
                snprintf(tok, sizeof tok, "%s%d:X", n > 1 ? " " : "", n);
            strcat(list, tok);
        }
        snprintf(x->name, sizeof x->name, "socket %s", pos[i].ref);
        x->type = (ic_type_t){ x->name, x->pins_list, xs_eval, 0, 0, 0, TECH_TTL };
        if (a->blk.nports >= (int)(sizeof a->ports / sizeof a->ports[0]) - XT_MAX) break;
        port_t *pt = &a->ports[a->blk.nports];
        if (!port_init_wires(pt, &a->blk, pos[i].ref, x->npins == 28 ? SOCKET_DIP28_FAMILY :
                             x->npins == 24 ? SOCKET_DIP24_FAMILY :
                             x->npins == 20 ? SOCKET_DIP20_FAMILY : SOCKET_DIP16_FAMILY, x->npins))
            continue;
        pt->tight = true;
        x->port = pt;
        a->nxs++;
        a->blk.nports++;
    }
    xt_setup(a);
}

/* The pads a lead can be soldered to: the CPU's R/W, /HALT, PHI2 and /RESET pins (the four the
 * Ultimate1MB's fitting takes), as ports of family "lead" named "U8.36" and so on. */
static void xt_setup(atari800_t *a) {
    static const int cpu_pin[XT_MAX] = { 36, 35, 39, 40 };
    static const char *const names[XT_MAX] = { "U8.36", "U8.35", "U8.39", "U8.40" };
    net_sim_t *s = &a->sim;
    int cpu = net_sim_find_part(s, "U8");
    for (int k = 0; cpu >= 0 && k < XT_MAX; k++) {
        if (a->blk.nports >= (int)(sizeof a->ports / sizeof a->ports[0])) break;
        int pin = part_pin(&s->parts[cpu], cpu_pin[k]);
        int net = pin >= 0 ? s->pins[pin].net : -1;
        port_t *pt = &a->ports[a->blk.nports];
        if (!port_init_wires(pt, &a->blk, names[k], FLYING_LEAD_FAMILY, 1)) continue;
        pt->tight = true;
        a->xt[a->nxt++] = (struct xe_tap){ pt, pin, net >= 0 ? xs_role_of_net(s->bd->nets[net]) : XR_NONE };
        a->blk.nports++;
    }
}

/* A position's state from its link and its part. */
static void xs_update(atari800_t *a) {
    net_sim_t *s = &a->sim;
    for (int i = 0; i < a->nxs; i++) {
        struct xe_socket *x = &a->xs[i];
        sim_part_t *p = &s->parts[x->part];
        int want = x->port->link ? XS_PLUG : (x->state == XS_PLUG || p->removed) ? XS_EMPTY : XS_CHIP;
        if (want == XS_EMPTY && x->state == XS_EMPTY && !p->removed) want = XS_CHIP;   /* the fault was cleared: the chip is back */
        if (want == x->state) continue;
        if (want == XS_PLUG) {
            ic_bind_type(s, x->part, &x->type);
            p->removed = false;
        } else if (x->state == XS_PLUG) {
            for (int n = 1; n <= x->npins; n++)
                if (x->pin[n] >= 0 && !(s->pins[x->pin[n]].flags & PIN_POWER)) net_sim_drive(s, x->pin[n], DRV_Z);
            if (x->stock) ic_bind_type(s, x->part, x->stock);
            p->removed = true;                      /* the plug came out: the socket is empty */
        }
        x->state = want;
        net_sim_mark_dirty(s, x->part);
    }
    /* The fast path makes the cycles on the sockets when the MMU socket holds a plug and the
     * memory positions (the DRAMs and the EMMU) are all the board's own chips, whose RAM the fast
     * path keeps as it does on a stock machine, or none of them is. The OS ROM socket may hold
     * either. Any other mix runs at pin level. */
    int mem_chips = 0, mem_n = 0;
    a->xs_any = false;
    a->xs_os_plug = a->xs_basic_plug = false;
    a->xs_mmu_chip = true;
    for (int i = 0; i < a->nxs; i++) {
        struct xe_socket *x = &a->xs[i];
        if (x->state != XS_CHIP) a->xs_any = true;
        if (x->kind == XK_OS) { a->xs_os_plug = x->state != XS_CHIP; continue; }
        if (x->kind == XK_BASIC) { a->xs_basic_plug = x->state != XS_CHIP; continue; }
        if (x->kind == XK_MMU) { a->xs_mmu_chip = x->state == XS_CHIP; continue; }
        mem_n++;
        if (x->state == XS_CHIP) mem_chips++;
    }
    /* With the board's own MMU, the fast path makes its cycles on the sockets only when the
     * memory positions all hold the board's chips: then only the ROM sockets differ. */
    bool mmu_plug = false;
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].kind == XK_MMU && a->xs[i].state == XS_PLUG) mmu_plug = true;
    a->xs_fast = a->nxs > 0 && ((mmu_plug && (mem_chips == 0 || mem_chips == mem_n)) ||
                                (a->xs_mmu_chip && mem_chips == mem_n));
    a->xs_board_ram = a->xs_fast && mem_chips == mem_n;
    a->xs_mem_plug = false;
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].kind != XK_OS && a->xs[i].kind != XK_BASIC && a->xs[i].state == XS_PLUG) a->xs_mem_plug = true;
    bool leads = false;
    for (int k = 0; k < a->nxt; k++) if (a->xt[k].port->link) leads = true;
    a->xs_rom_only = a->xs_fast && a->xs_mmu_chip && a->xs_board_ram && !leads;
    a->xs_os_in = a->xs_basic_in = false;
    for (int i = 0; i < a->nxs; i++) {
        if (a->xs[i].kind == XK_OS && a->xs[i].state == XS_PLUG) a->xs_os_in = true;
        if (a->xs[i].kind == XK_BASIC && a->xs[i].state == XS_PLUG) a->xs_basic_in = true;
    }
    a->xs_rom_prev = 0;
    a->xs_nplug = 0;
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].state == XS_PLUG) a->xs_plug_port[a->xs_nplug++] = a->xs[i].port;
    for (int k = 0; k < a->nxt; k++)
        if (a->xt[k].port->link) a->xs_plug_port[a->xs_nplug++] = a->xt[k].port;
    a->xs_nh = 0;
    a->xs_fresh = false;                /* the fast path writes every hole on its next phase */
    a->xc_valid = false;                /* and learns again */
    for (int r = 0; r < 96; r++) a->xs_role_first[r] = -1;
    for (int i = 0; i < a->nxs + a->nxt; i++) {
        bool tap = i >= a->nxs;
        port_t *pt = tap ? a->xt[i - a->nxs].port : a->xs[i].port;
        if (tap ? !pt->link : a->xs[i].state != XS_PLUG) continue;
        int npins = tap ? 1 : a->xs[i].npins;
        for (int n = 1; n <= npins; n++) {
            int role = tap ? a->xt[i - a->nxs].role : a->xs[i].role[n];
            if (role == XR_NONE) continue;
            int h = a->xs_nh++;
            a->xs_h_port[h] = pt;
            a->xs_h_pin[h] = (uint8_t)n;
            a->xs_h_role[h] = (uint8_t)role;
            a->xs_h_next[h] = a->xs_role_first[role];
            a->xs_role_first[role] = (int16_t)h;
        }
    }
}

/* A clear of the position's fault puts the board's chip back in an empty socket. */
/* The 130XE's EMMU build (parameter "emmu"): U34's chip model, also as the socket's own chip,
 * and U35 fitted or not. The caller rebuilds. */
static void xe_apply_emmu(atari800_t *a) {
    if (!a->xe || a->p_xe_emmu < 0) return;
    net_sim_t *s = &a->sim;
    const ic_type_t *t = a->xe_custom_emmu ? &IC_EMMU_C025953 : &IC_EMMU;
    bool chip_in = true;
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].part == a->p_xe_emmu) {
            a->xs[i].stock = t;
            chip_in = a->xs[i].state == XS_CHIP;
        }
    if (chip_in) {
        sim_part_t *p = &s->parts[a->p_xe_emmu];
        free(p->state);
        p->state = NULL;
        p->state_size = 0;
        ic_bind_type(s, a->p_xe_emmu, t);
        if (p->reset) p->reset(s, p);
        net_sim_mark_dirty(s, a->p_xe_emmu);
    }
    if (a->p_xe_u35 >= 0) s->parts[a->p_xe_u35].removed = a->xe_custom_emmu;
}

static bool xs_empty_ok(const atari800_t *a, int part) {
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].part == part) return a->xs[i].state != XS_CHIP;
    return false;
}

/* What the PIA drives on its pin 16, for the board-mod wire at pin level. */
static drive_t xs_pb6_wire_drive(atari800_t *a) {
    if (!a->pb6_wire || a->p_pia < 0) return DRV_Z;
    int pin = part_pin(&a->sim.parts[a->p_pia], 16);
    return pin >= 0 ? a->sim.pins[pin].drive : DRV_Z;
}

/* What a hole shows the plug: the net's drivers but the hole itself; where the solver keeps the
 * net's level elsewhere (the buses), that level, carried with no strength, as the chip blocks'
 * bridges do. */
static drive_t xs_hole(net_sim_t *s, int pin) {
    if (pin < 0) return DRV_Z;
    drive_t d = slot_wire(s, pin);
    return DRV_STRENGTH(d) > S_Z ? d : DRIVE(S_Z, net_sim_read(s, pin));
}

static void xs_eval(net_sim_t *s, sim_part_t *p) {
    atari800_t *a = p->user;
    struct xe_socket *me = xs_of_part(a, (int)(p - s->parts));
    if (!me || !me->port->link) return;
    /* one plugged socket does the work for all of them; the others hand their wake-up to it */
    struct xe_socket *worker = NULL;
    for (int i = 0; i < a->nxs && !worker; i++)
        if (a->xs[i].state == XS_PLUG) worker = &a->xs[i];
    if (me != worker) { net_sim_mark_dirty(s, worker->part); return; }
    /* A plug may span several sockets (srambo_1 sits in the MMU, EMMU and DRAM positions at once):
     * every plugged socket shows its pads as they stand now, the plugs settle once, and what they
     * drive goes back onto every plugged socket's pads. */
    for (int i = 0; i < a->nxs; i++) {
        struct xe_socket *x = &a->xs[i];
        if (x->state != XS_PLUG) continue;
        for (int n = 1; n <= x->npins; n++)
            x->port->out[n] = x->role[n] == XR_PB6W ? xs_pb6_wire_drive(a) : xs_hole(s, x->pin[n]);
    }
    /* a lead carries its pad's level to the plug; nothing a lead drives comes back onto the pad */
    for (int k = 0; k < a->nxt; k++)
        if (a->xt[k].port->link && a->xt[k].pin >= 0)
            a->xt[k].port->out[1] = DRIVE(S_Z, net_sim_read(s, a->xt[k].pin));   /* the pad's level, its own pin's drive included */
    a->xs_fresh = false;
    ports_exchange(a->xs_plug_port, a->xs_nplug);
    for (int i = 0; i < a->nxs; i++) {
        struct xe_socket *x = &a->xs[i];
        if (x->state != XS_PLUG) continue;
        for (int n = 1; n <= x->npins; n++)
            if (x->pin[n] >= 0 && !(s->pins[x->pin[n]].flags & PIN_POWER)) net_sim_drive(s, x->pin[n], x->port->in[n]);
    }
}

/* The board's address and control lines reach a socket part through the solver's bus, which
 * wakes no reader; the bus cycle wakes the sockets at each step instead, as it does the muxes. */
static void xs_wake(atari800_t *a) {
    for (int i = 0; i < a->nxs; i++)
        if (a->xs[i].state == XS_PLUG) { net_sim_mark_dirty(&a->sim, a->xs[i].part); return; }
}

/* A lead's pad is on a net the plug does not read through a part, so nothing wakes the plug when
 * the CPU changes it (PHI2, R/W): once the nets have settled, the plugs look again. */
static void xs_leads_settle(atari800_t *a) {
    for (int k = 0; k < a->nxt; k++)
        if (a->xt[k].port->link) { xs_wake(a); net_sim_settle(&a->sim); return; }
}

/* ---- the fast path's bus cycle on the sockets ---- */

typedef struct {
    uint16_t ad;
    bool write, antic, refresh;
    uint8_t wdata, portb;
    bool pb6_wire;
    uint8_t msel;                       /* the board's own MMU's selects (xs_mmu_chip), XL_SEL_* */
} xs_cycle_t;

/* Sets every plugged socket's holes from the board's side for one phase of the cycle. */
static void xs_present(atari800_t *a, const xs_cycle_t *c, bool ras, bool phi2, bool cas, uint8_t ra,
                       bool data_out, drive_t caslow, drive_t cashigh) {
    drive_t v[96];
    v[XR_NONE] = DRV_Z;
    v[XR_VCC] = DRIVE(S_SUPPLY, 1);
    v[XR_GND] = DRIVE(S_SUPPLY, 0);
    for (int i = 0; i < 16; i++) v[XR_A0 + i] = DRV_BIT((c->ad >> i) & 1);
    v[XR_RW] = DRV_BIT(!c->write);
    v[XR_RST] = DRV_HI;                 /* the fast path never runs with /RESET low */
    for (int i = 0; i < 8; i++) v[XR_PB0 + i] = DRV_BIT((c->portb >> i) & 1);
    v[XR_PB6W] = c->pb6_wire ? DRV_BIT((c->portb >> 6) & 1) : DRV_Z;
    v[XR_RD4] = DRV_BIT(a->f_rd4);
    v[XR_RD5] = DRV_BIT(a->f_rd5);
    v[XR_REF] = DRV_BIT(!c->refresh);
    v[XR_MPD] = DRV_HI;
    v[XR_HALT] = v[XR_MHALT] = DRV_BIT(!c->antic && !c->refresh);
    v[XR_PHI2] = DRV_BIT(phi2);
    v[XR_RAS] = DRV_BIT(ras);
    v[XR_CAS] = DRV_BIT(cas);
    v[XR_WE] = DRV_BIT(!(c->write && phi2));
    for (int i = 0; i < 8; i++) v[XR_RA0 + i] = DRV_BIT((ra >> i) & 1);
    for (int i = 0; i < 8; i++) v[XR_D0 + i] = data_out ? DRV_BIT((c->wdata >> i) & 1) : DRV_Z;
    v[XR_CASLOW] = caslow;
    v[XR_CASHIGH] = cashigh;
    /* the board's own MMU drives the ROM sockets' selects */
    v[XR_OS] = DRV_BIT(!(c->msel & XL_SEL_OS));
    v[XR_BASIC] = DRV_BIT(!(c->msel & XL_SEL_BASIC));
    /* only the roles whose level moved since the last phase need writing */
    for (int r = 0; r < XR_PB6W + 1; r++) {
        if (r >= XR_OS && r <= XR_FA15 && !(a->xs_mmu_chip && (r == XR_OS || r == XR_BASIC))) continue;
        if (a->xs_fresh && a->xs_last[r] == v[r]) continue;
        a->xs_last[r] = v[r];
        for (int h = a->xs_role_first[r]; h >= 0; h = a->xs_h_next[h]) a->xs_h_port[h]->out[a->xs_h_pin[h]] = v[r];
    }
    a->xs_fresh = true;
    ports_exchange(a->xs_plug_port, a->xs_nplug);
    /* The MMU position's outputs (/OS, /CI, ...) are nets other holes are on too (the OS ROM
     * socket's /CE): each such hole shows what the other holes on its net drive, and the plugs
     * settle again if that moved anything. */
    bool moved = false;
    for (int r = XR_OS; r <= XR_FA15; r++)
        if (!(a->xs_mmu_chip && (r == XR_OS || r == XR_BASIC)))
        for (int h = a->xs_role_first[r]; h >= 0; h = a->xs_h_next[h]) {
            drive_t d = DRV_Z;
            for (int o = a->xs_role_first[r]; o >= 0; o = a->xs_h_next[o])
                if (o != h) d = drive_join(d, a->xs_h_port[o]->in[a->xs_h_pin[o]]);
            if (a->xs_h_port[h]->out[a->xs_h_pin[h]] != d) { a->xs_h_port[h]->out[a->xs_h_pin[h]] = d; moved = true; }
        }
    if (moved) ports_exchange(a->xs_plug_port, a->xs_nplug);
}

/* What the plugs drive on a net of the board, joined; DRV_Z when nothing does. */
static drive_t xs_read(const atari800_t *a, int role) {
    drive_t d = DRV_Z;
    for (int h = a->xs_role_first[role]; h >= 0; h = a->xs_h_next[h]) d = drive_join(d, a->xs_h_port[h]->in[a->xs_h_pin[h]]);
    return d;
}
/* A TTL or NMOS input on a net nothing drives reads high. */
static bool xs_level(const atari800_t *a, int role) {
    drive_t d = xs_read(a, role);
    return DRV_STRENGTH(d) == S_Z ? true : DRV_LEVEL(d);
}

/* One machine cycle on the sockets. Returns the byte on the data bus at the end of PHI2 (the CPU's
 * own on a write; what the plugs drive on a RAM read, $FF where nothing drives), and the MMU
 * socket's selects in *sel as XL_SEL_* bits (set = selected). */
static uint8_t xs_cycle(atari800_t *a, const xs_cycle_t *c, uint8_t *sel) {
    unsigned row = c->ad & 0xFFu;
    /* /RAS rises: the end of the last cycle, HALT already saying whose this one is */
    xs_time(a, false);
    xs_present(a, c, true, false, true, (uint8_t)row, false, DRV_Z, DRV_Z);
    /* row out, /RAS falls */
    xs_present(a, c, false, false, true, (uint8_t)row, false, DRV_Z, DRV_Z);
    bool ci = a->xs_mmu_chip ? !(c->msel & XL_SEL_CI) : xs_level(a, XR_CI);   /* FREDDIE latches /CASINH with R/W */
    drive_t man = xs_read(a, XR_CASMAN), bnk = xs_read(a, XR_CASBNK);
    /* the column: RA0 = FA14, RA1-RA6 = A8-A13, RA7 = FA15, from the EMMU position */
    unsigned col = (unsigned)xs_level(a, XR_FA14) | (((c->ad >> 8) & 0x3Fu) << 1) | ((unsigned)xs_level(a, XR_FA15) << 7);
    bool cas = !(ci && !c->refresh);
    xs_time(a, true);
    xs_present(a, c, false, true, cas, (uint8_t)col, c->write, cas ? DRV_HI : man, cas ? DRV_HI : bnk);
    uint8_t v = 0;
    for (int b = 0; b < 8; b++) {
        drive_t d = xs_read(a, XR_D0 + b);
        v |= (uint8_t)((DRV_STRENGTH(d) == S_Z ? 1 : DRV_LEVEL(d)) << b);
    }
    if (a->xs_mmu_chip) {
        *sel = c->msel;
        return c->write ? c->wdata : v;
    }
    *sel = (uint8_t)((!xs_level(a, XR_OS) ? XL_SEL_OS : 0) | (!xs_level(a, XR_BASIC) ? XL_SEL_BASIC : 0) |
                     (!xs_level(a, XR_IO) ? XL_SEL_IO : 0) | (!xs_level(a, XR_S4) ? XL_SEL_S4 : 0) |
                     (!xs_level(a, XR_S5) ? XL_SEL_S5 : 0) | (!ci ? XL_SEL_CI : 0));
    return c->write ? c->wdata : v;
}

/* Forgets what the fast path learned through the sockets. */
static void xs_forget(atari800_t *a) {
    if (++a->xc_gen == 0) {             /* the generations went round: clear them all */
        memset(a->xc, 0, sizeof a->xc);
        a->xc_gen = 1;
    }
    a->xc_valid = false;
}

/* How long a plug may go on working by itself after a write it took (a flash chip programs or
 * erases for up to 100 ms): its answers are not learned until then. */
#define XC_PLUG_QUIET 180000u           /* machine cycles, about 0.1 s */

/* What an access gets, once the selects are known: the board's own ROM, cartridge or RAM, or the
 * byte the plugs answered with (bus). */
static uint8_t xs_value(atari800_t *a, uint16_t ad, uint8_t sel, bool antic, int bus) {
    if (sel & XL_SEL_OS)    return a->xs_os_plug ? (uint8_t)bus : a->xl_os_rom[ad & 0x3FFFu];
    if (sel & XL_SEL_BASIC) return a->xs_basic_plug ? (uint8_t)bus : a->xl_basic_rom[ad & 0x1FFFu];
    if (sel & (XL_SEL_S4 | XL_SEL_S5)) return fast_cart(a, ad);
    if (sel & XL_SEL_IO) return 0xFF;
    if (!(sel & XL_SEL_CI) && a->xs_board_ram) return *fast_ram(a, ad, antic);
    return (uint8_t)bus;
}

/* Whether the byte came from behind the sockets (a plug, or nothing), rather than a chip of the
 * board's own. */
static bool xs_from_bus(const atari800_t *a, uint8_t sel) {
    if (sel & XL_SEL_OS) return a->xs_os_plug;
    if (sel & XL_SEL_BASIC) return a->xs_basic_plug;
    if (sel & (XL_SEL_S4 | XL_SEL_S5 | XL_SEL_IO)) return false;
    return (sel & XL_SEL_CI) || !a->xs_board_ram;
}

/* The fast path's memory read and write in socket mode.
 *
 * With socket_cycles "all", every access is a full cycle on the sockets' pins. With "learned"
 * (the default), the fast path keeps what those cycles showed it, as it keeps a cartridge's
 * pages: while PORTB, RD4/RD5 and what is in the sockets stay as they are, an address's selects
 * are what its last cycle answered, and a byte from behind the sockets is what was last read
 * there or written there. What it assumes of a plug: it answers from the pins the cycle presents,
 * and keeps what is written to it. So:
 *   - every write is a full cycle;
 *   - a write that reaches neither the board's RAM nor its own chips (a plug's register, a flash)
 *     forgets everything learned, and plug answers are not learned for 0.1 s after it, while a
 *     flash chip may still be busy; a write to the board's IO pages other than GTIA, POKEY and
 *     ANTIC also forgets (a plug may watch them: PORTB);
 *   - a read is a full cycle unless its selects, and for a byte from behind the sockets the
 *     byte, are known; ANTIC's refresh cycles, which carry nothing, are not made.
 * tests/ramx.sh runs Level both ways and compares them frame by frame. */
static uint8_t xs_fast_access(atari800_t *a, uint16_t ad, bool write, uint8_t wdata, bool antic, bool refresh) {
    uint8_t pb = fast_xl_portb(a), rd = (uint8_t)(a->f_rd4 | a->f_rd5 << 1 | a->pb6_wire << 2);
    /* Learned, with only the ROM sockets holding anything but the board's own chips (and no
     * leads): the board's MMU decodes, and only a read the MMU sends to a plugged ROM socket is
     * made on its pins. A ROM socket's chip sees nothing on its pins but its address and selects,
     * so the cycles between are not made; when there were some, the chip is first shown its
     * select going away, as those cycles did. An empty ROM socket drives nothing: the bus reads
     * $FF there. */
    if (a->xs_learn && a->xs_rom_only) {
        uint8_t sel = fast_xl_sel(a, ad);
        a->xs_sel_now = sel;
        if (refresh) return 0xFF;
        if (write) {
            if (!(sel & XL_SEL_CI)) *fast_ram(a, ad, antic) = wdata;
            return wdata;
        }
        bool os = (sel & XL_SEL_OS) && a->xs_os_plug, basic = (sel & XL_SEL_BASIC) && a->xs_basic_plug;
        if (!(os && a->xs_os_in) && !(basic && a->xs_basic_in)) return xs_value(a, ad, sel, antic, 0xFF);
        xs_cycle_t c = { .ad = ad, .antic = antic, .portb = pb, .pb6_wire = a->pb6_wire, .msel = sel };
        xs_time(a, false);
        if (a->xs_rom_prev + 1 != a->sim.cycle) {
            xs_cycle_t off = c;
            off.msel = 0;
            xs_present(a, &off, false, false, true, (uint8_t)ad, false, DRV_Z, DRV_Z);
        }
        a->xs_rom_prev = a->sim.cycle;
        /* the address and the select out; the data taken at the end of PHI2 */
        xs_present(a, &c, false, false, true, (uint8_t)ad, false, DRV_Z, DRV_Z);
        xs_time(a, true);
        ports_exchange(a->xs_plug_port, a->xs_nplug);
        uint8_t v = 0;
        for (int b = 0; b < 8; b++) {
            drive_t d = xs_read(a, XR_D0 + b);
            v |= (uint8_t)((DRV_STRENGTH(d) == S_Z ? 1 : DRV_LEVEL(d)) << b);
        }
        return xs_value(a, ad, sel, antic, v);
    }
    int t = antic ? 1 : 0;
    struct xc_entry *e = &a->xc[t][ad];
    if (a->xs_learn) {
        if (!a->xc_valid || pb != a->xc_pb || rd != a->xc_rd) {
            xs_forget(a);
            a->xc_pb = pb;
            a->xc_rd = rd;
            a->xc_valid = true;
        }
        if (refresh) return 0xFF;
        if (!write && e->gen == a->xc_gen) {
            a->xs_sel_now = e->sel;
            if (!xs_from_bus(a, e->sel)) return xs_value(a, ad, e->sel, antic, 0xFF);
            if (e->dgen == a->xc_gen) return e->data;
        }
    }
    xs_cycle_t c = { .ad = ad, .write = write, .antic = antic, .refresh = refresh, .wdata = wdata,
                     .portb = pb, .pb6_wire = a->pb6_wire, .msel = a->xs_mmu_chip ? fast_xl_sel(a, ad) : 0 };
    uint8_t sel, v = xs_cycle(a, &c, &sel);
    a->xs_sel_now = sel;
    bool bus = xs_from_bus(a, sel);
    if (write && !(sel & XL_SEL_CI) && a->xs_board_ram) *fast_ram(a, ad, antic) = wdata;
    if (!a->xs_learn) return write ? wdata : xs_value(a, ad, sel, antic, v);
    if (refresh) return 0xFF;
    uint8_t pg = (uint8_t)(ad >> 8);
    bool plug_ram = !(sel & XL_SEL_CI) && !a->xs_board_ram;     /* RAM behind the sockets */
    if (write && ((bus && !plug_ram) || ((sel & XL_SEL_IO) && pg != 0xD0 && pg != 0xD2 && pg != 0xD4))) {
        xs_forget(a);
        if (bus && !plug_ram) a->xc_plug_quiet = a->sim.cycle + XC_PLUG_QUIET;
        return wdata;
    }
    e = &a->xc[t][ad];
    e->gen = a->xc_gen;
    e->sel = sel;
    if (write) {
        if (plug_ram) {
            e->data = wdata;
            e->dgen = a->xc_gen;
            struct xc_entry *o = &a->xc[1 - t][ad];   /* the other may see another cell */
            if (o->dgen == a->xc_gen) o->dgen = (uint16_t)(a->xc_gen - 1);
        }
        return wdata;
    }
    /* A chip in a ROM socket is read afresh each time: whether a slow part answers in time
     * depends on the address before. */
    bool rom = (sel & XL_SEL_OS) || (sel & XL_SEL_BASIC);
    if (bus && !rom && (plug_ram || a->sim.cycle >= a->xc_plug_quiet)) {
        e->data = v;
        e->dgen = a->xc_gen;
    }
    return xs_value(a, ad, sel, antic, v);
}

port_t *atari800_socket_port(atari800_t *a, const char *ref) {
    for (int i = 0; i < a->nxs; i++)
        if (!strcmp(a->xs[i].port->name, ref)) return a->xs[i].port;
    for (int k = 0; k < a->nxt; k++)
        if (!strcmp(a->xt[k].port->name, ref)) return a->xt[k].port;
    return NULL;
}
