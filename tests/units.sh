#!/bin/bash
# Small self-contained tests of pieces that do not need a whole machine.
cd "$(dirname "$0")/.."
OUT=$(mktemp -d /tmp/fujibench-units.XXXXXX)
fail=0
run() { # name, sources...
    local name=$1; shift
    if gcc -std=c11 -Wall -Wextra -Werror -Isrc -Ifirmware/cart -o "$OUT/$name" "$@" 2> "$OUT/$name.log" && "$OUT/$name" > "$OUT/$name.out" 2>&1
    then echo "PASS  $name   ($(tail -1 "$OUT/$name.out"))"
    else echo "FAIL  $name   (see $OUT/$name.log and $OUT/$name.out)"; fail=$((fail + 1)); fi
}
run pio tests/pio/pio_test.c src/pio.c
run cart-mapper firmware/cart/mapper_test.c firmware/cart/mapper.c
run graph tests/blocks/graph_test.c src/graph/graph.c
run pin-run tests/blocks/pin_run_test.c src/net_sim.c src/graph/graph.c -lm
run pin-in-run tests/blocks/pin_in_run_test.c src/net_sim.c src/graph/graph.c -lm
run link_time tests/blocks/link_time_test.c src/graph/graph.c
run tight_time tests/blocks/tight_time_test.c src/graph/graph.c
run seat tests/blocks/seat_test.c src/graph/graph.c
run port_in_run tests/blocks/port_in_run_test.c src/graph/graph.c
# Atari 1050: the UDN-5713M stepper driver (U2/U3) at its pins, and the Tandon TM50-1 mechanism at
# its harness connectors J6/J10/J11/J14/J15 and the spindle belt (-O2: about 1.5 s of drive time)
run udn5713m tests/blocks/udn5713m_test.c src/blocks/udn5713m/udn5713m.c src/graph/graph.c src/graph/state.c
run tm50 -O2 tests/blocks/tm50_test.c src/blocks/tm50/tm50.c src/flux.c src/graph/graph.c src/graph/state.c -lm
# the 5.25" floppy mechanism at its 34 pin and power connectors (-O2: it runs 5 s of drive time)
run floppy525 -O2 tests/blocks/floppy525_test.c src/blocks/floppy525/floppy525.c src/flux.c src/graph/graph.c src/graph/state.c -lm
# the Atari 9 V AC adapter at its plug (family atari-9vac), and the 1050's supply section (bridge,
# doubler, 7805, 7812 from the net list) fed by it through J13: the rails up, and down when it is
# unplugged (-std=gnu11: analog.c uses M_PI; -O2: it runs about 70 s of circuit time)
run atari_9vac tests/blocks/atari_9vac_test.c src/blocks/atari_9vac/atari_9vac.c src/graph/graph.c src/graph/state.c -lm
run a1050_supply -std=gnu11 -O2 -Isrc/chips tests/blocks/a1050_supply_test.c src/blocks/atari_9vac/atari_9vac.c src/chips/reg78xx.c src/analog.c src/graph/graph.c src/graph/state.c -lm
run cart tests/blocks/cart_test.c src/blocks/cart/cart.c src/graph/graph.c firmware/cart/mapper.c
run srambo tests/blocks/srambo_test.c src/blocks/srambo/srambo.c src/chips/as6c4008.c src/graph/graph.c
run u1mb tests/blocks/u1mb_test.c src/blocks/u1mb/u1mb.c src/chips/sst39sf040.c src/chips/as6c4008.c src/graph/graph.c
# Atari disk images (ATR/XFD) as the flux tracks the 810, 1050 and XF551 lay down, and back (-O2: it runs a WD1772 over them)
run atr-flux -O2 tests/diskimage/atr_flux_test.c src/diskimage/atr.c src/diskimage/atr_flux.c src/flux.c src/chips/wd1772.c -lm
# the WD279X floppy controller (Atari 1050's U13) as a model and a 40 pin block, against synthetic flux
run wd279x tests/blocks/wd279x_test.c src/chips/wd279x.c src/chips/wd1772.c src/blocks/wd279x/wd279x.c src/graph/graph.c -lm
# Atari 1050 spindle servo: the LM2917 (U5) against its data sheet, the TM50 spindle drive (motor,
# tach, belt, flywheel), and the closed loop on the 1050's servo parts (-O2: about 25 s of drive time)
run lm2917 -O2 -D_DEFAULT_SOURCE tests/blocks/lm2917_test.c src/blocks/lm2917/lm2917.c src/analog.c src/graph/graph.c src/graph/state.c -lm
run tm50-spindle -O2 tests/blocks/tm50_spindle_test.c src/blocks/tm50_spindle/tm50_spindle.c src/graph/graph.c src/graph/state.c -lm
run spindle-servo -O2 -D_DEFAULT_SOURCE -Itests/blocks tests/blocks/spindle_servo_test.c tests/blocks/spindle_rig.c src/blocks/lm2917/lm2917.c src/blocks/tm50_spindle/tm50_spindle.c src/analog.c src/graph/graph.c src/graph/state.c -lm
# Atari 1050 read chain and write/erase chain (FSM sheet 1, U15 on sheet 3): the uA733, NE592,
# 74LS221 and 74LS123 against their data sheets, the section's operating point against Sams CD13,
# reading and writing on a stand-in head and on the TM50-1 block, faults (-O2: about 8 s)
run a1050-rw -O2 -D_DEFAULT_SOURCE tests/blocks/a1050_rw_test.c src/blocks/atari1050/rw1050.c src/blocks/ua733/ua733.c src/blocks/ne592/ne592.c src/chips/vidamp.c src/chips/ca3086_analog.c src/blocks/sn74221/sn74221.c src/blocks/sn74123/sn74123.c src/blocks/ttl/ttl.c src/blocks/lm311/lm311.c src/blocks/sn7474/sn7474.c src/blocks/ttl7400/ttl7400.c src/blocks/sn7402/sn7402.c src/blocks/tm50/tm50.c src/flux.c src/analog.c src/graph/graph.c src/graph/state.c -lm
# the Atari 1050 block: its jacks, an SIO host bit-banging command frames, and with the owner's ROM
# image (A800HW_1050_ROM; "not run" without it) the drive's own firmware homing, answering STATUS,
# reading SD/ED disks laid down as a 1050 writes them, writing, write protect, DD refused (with
# A800HW_1050_ANALOG also one read through the TM50-1 block and the analog read chain: minutes)
run atari1050 -std=gnu11 -O2 -Isrc/chips tests/blocks/atari1050_test.c src/blocks/atari1050/atari1050.c src/blocks/atari1050/drive1050.c src/blocks/atari1050/chain1050.c src/blocks/atari1050/rw1050.c src/blocks/ua733/ua733.c src/blocks/ne592/ne592.c src/chips/vidamp.c src/chips/ca3086_analog.c src/blocks/sn74221/sn74221.c src/blocks/sn74123/sn74123.c src/blocks/ttl/ttl.c src/blocks/lm311/lm311.c src/blocks/sn7474/sn7474.c src/blocks/ttl7400/ttl7400.c src/blocks/sn7402/sn7402.c src/blocks/tm50/tm50.c src/analog.c src/chips/wd279x.c src/chips/wd1772.c src/chips/riot6532.c src/chips/chips_impl.c src/diskimage/atr.c src/diskimage/atr_flux.c src/flux.c src/blocks/atari_9vac/atari_9vac.c src/graph/graph.c src/graph/state.c -lm
# The MCS-48 core (8048/8049/8050/8035/8039/8040) against Intel's manuals, and the 8040 block at its
# pins on a mini XF551 board (the 74LS373 block latching the EPROM's address on ALE).
run mcs48 tests/blocks/mcs48_test.c src/chips/mcs48.c
run i8040 tests/blocks/i8040_test.c src/blocks/i8040/i8040.c src/chips/mcs48.c src/blocks/sn74373/sn74373.c src/graph/graph.c
run antic-vscroll tests/blocks/antic_vscroll_test.c src/chips/antic.c
run gtia-pipe tests/blocks/gtia_pipe_test.c src/chips/gtia.c -lm
run gtia-pm tests/blocks/gtia_pm_test.c src/chips/gtia.c -lm
run tv-split tests/blocks/tv_split_test.c src/tv.c src/graph/state.c src/graph/graph.c -lm
run multiserial-chips tests/blocks/multiserial_chips_test.c src/blocks/max3221/max3221.c src/blocks/tca9555/tca9555.c src/graph/state.c src/graph/graph.c
run a5200-chips tests/blocks/a5200_chips_test.c src/blocks/sally/sally.c src/blocks/antic/antic.c src/blocks/gtia/gtia.c src/blocks/pokey/pokey.c src/chips/antic.c src/chips/gtia.c src/chips/pokey.c src/chips/chips_impl.c src/graph/state.c src/graph/graph.c -lm
# The 5200 tests need the 5200 BIOS (A5200_BIOS) and skip without it; the cartridge test also uses the images from tools/a5200_cc65_carts.sh.
[ -f "$HOME/.cache/fujibench/a5200/altirra_5200_os.rom" ] && export A5200_BIOS=${A5200_BIOS:-$HOME/.cache/fujibench/a5200/altirra_5200_os.rom}
A5200_SRC="src/blocks/atari5200/atari5200.c src/blocks/sally/sally.c src/blocks/antic/antic.c src/blocks/gtia/gtia.c src/blocks/pokey/pokey.c src/chips/antic.c src/chips/gtia.c src/chips/pokey.c src/chips/chips_impl.c src/blocks/memchip/memchip.c src/chips/memchip.c src/chips/chip_record.c src/chips/memparts.c src/graph/state.c src/blocks/cx52/cx52.c src/a5200_cable.c src/graph/graph.c src/blocks/monitor/monitor.c src/tv.c"
run atari5200 tests/blocks/atari5200_test.c $A5200_SRC -lm
run a5200-cart tests/blocks/atari5200_cart_test.c $A5200_SRC src/blocks/atari5200_cart/atari5200_cart.c src/png_out.c -lm -lz
run a5200-rf-readers tests/blocks/atari5200_rf_readers_test.c $A5200_SRC src/blocks/atari5200_cart/atari5200_cart.c -lm
# A test that needs a whole computer. The test itself is held to -Werror like the others; the
# simulator's sources (SIM_SRC in CMakeLists.txt, plus the cartridge block the computers use)
# are compiled with warnings off, since they are not written to -Werror.
MACHINE_SRC="src/net_sim.c src/chips/ic_models.c src/chips/ic_models_xl.c src/chips/ic_models_a2.c
  src/flux.c src/paste.c src/analog.c src/blocks/atari800/atari800.c src/blocks/atari800/atari800_board_data.c
  src/blocks/atari800/atari800xl_board_data.c src/blocks/atari800/atari130xe_board_data.c src/d810_board_data.c
  src/bench.c src/sio_cable.c src/chips/antic.c src/chips/gtia.c src/chips/pokey.c src/chips/pia6520.c src/cartridge.c
  src/drive810.c src/drive810_board.c src/chips/fd1771.c src/chips/riot6532.c src/png_out.c src/chips/chips_impl.c
  src/logic.c roms/altirraos_800.c roms/altirraos_xl.c roms/altirra_basic.c
  roms/fuji_basic.c roms/drive810_fw.c src/graph/graph.c src/graph/state.c src/net_sim_state.c
  src/bench_cart.c src/blocks/cart/cart.c firmware/cart/mapper.c src/vidout.c"
FUJINET_SRC="src/blocks/fujinet/fujinet.c src/blocks/fujinet/esp32.c src/blocks/fujinet/board_data.c src/net_sim.c
  src/chips/ic_models.c src/tnfs.c src/fn_netio.c src/a850.c src/graph/graph.c roms/fujinet_autorun.c"
run_machine() { # name, test source, the sources it stands on
    local name=$1 inc="-Isrc -Isrc/chips -Iroms -Ifirmware/cart"
    if gcc -std=gnu11 -O2 -Wall -Wextra -Werror $inc -c -o "$OUT/$name.o" "$2" 2> "$OUT/$name.log" &&
       gcc -std=gnu11 -O2 -w $inc -o "$OUT/$name" "$OUT/$name.o" $3 -lm -lpthread 2>> "$OUT/$name.log" &&
       "$OUT/$name" > "$OUT/$name.out" 2>&1
    then echo "PASS  $name   ($(tail -1 "$OUT/$name.out"))"
    else echo "FAIL  $name   (see $OUT/$name.log and $OUT/$name.out)"; fail=$((fail + 1)); fi
}
run_machine sio-port tests/blocks/sio_port_test.c "$MACHINE_SRC"
run_machine fujinet tests/blocks/fujinet_test.c "$FUJINET_SRC"
run_machine paths tests/blocks/paths_test.c "$MACHINE_SRC"
run_machine monitor tests/blocks/monitor_test.c "$MACHINE_SRC src/tv.c src/blocks/monitor/monitor.c src/bench_monitor.c"
run_machine atari810 tests/blocks/atari810_test.c "$MACHINE_SRC src/blocks/atari810/atari810.c"
run_machine joystick tests/blocks/joystick_test.c "$MACHINE_SRC src/blocks/joystick/joystick.c src/bench_joystick.c"
run_machine tv-rows tests/blocks/tv_rows_test.c "$MACHINE_SRC src/tv.c src/blocks/monitor/monitor.c src/bench_monitor.c"
A2_SRC="src/blocks/apple2/apple2.c src/chips/chips_impl.c src/graph/graph.c src/graph/state.c src/tv.c src/blocks/monitor/monitor.c"
run_machine apple2-video tests/blocks/apple2_video_test.c "$A2_SRC"
# The command line does not name the board tool: no string literal in its source and nothing in
# --help. Limits: it reads string literals in src/main.c only (comments are stripped first; text
# built at run time or kept in other files is not seen), and --help only when ./fujibench has been
# built.
face=$(sed -e 's://.*$::' src/main.c | perl -0pe 's:/\*.*?\*/::gs' | grep -o '"[^"]*"' | grep -i kicad | grep -v '\.kicad_pcb"$')
if [ -z "$face" ]; then echo "PASS  face wording   (no board tool's name in the command line's strings)"
else echo "FAIL  face wording   (src/main.c shows: $face)"; fail=$((fail + 1)); fi
if [ -x ./fujibench ]; then
    if ./fujibench --help 2>&1 | grep -qi kicad
    then echo "FAIL  face wording   (--help names the board tool)"; fail=$((fail + 1))
    else echo "PASS  face wording   (--help)"; fi
fi
# every board carries the site's name on its front silkscreen (tools/stamp_fujibench.py puts it there)
for b in hardware/*/*.kicad_pcb; do
    if grep -A2 '(gr_text "fujibench.com"' "$b" | grep -q '(layer "F.SilkS")'
    then echo "PASS  silkscreen name   ($b)"
    else echo "FAIL  silkscreen name   ($b has no fujibench.com on F.SilkS: run tools/stamp_fujibench.py on it)"; fail=$((fail + 1)); fi
done
bash tests/atarist.sh || fail=$((fail + 1))
bash tests/atari2600.sh || fail=$((fail + 1))
bash tests/coleco.sh || fail=$((fail + 1))
bash tests/mos6581_resid.sh || fail=$((fail + 1))
bash tests/fujisid.sh || fail=$((fail + 1))
# each board's table in src/ is what its board file generates
tests/board_tables.sh || fail=$((fail + 1))
exit $fail
