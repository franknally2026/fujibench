#!/usr/bin/env bash
# Boot and television checks for every machine, run headless.
#
#   tests/smoke.sh            run everything
#   A800HW_DISK=/path/dos20s.atr A800HW_DISK_EXPECT='SELECT ITEM OR RETURN FOR MENU'
#                             the real disk the 810 boots; without it the run fails rather than skips
#   SMOKE_NO_NET=1            skip the FujiNet boots (they need the internet)
#   SMOKE_MIN_SPEED=90        lowest speed of the web bench, in percent of real time, that passes
#
# Each check runs the real program and reads what it prints. Exit status is the number of failures.
set -u
cd "$(dirname "$0")/.."
BIN=${FUJIBENCH:-./fujibench}
OUT=$(mktemp -d "${TMPDIR:-/tmp}/fujibench-smoke.XXXXXX")
pass=0; fail=0; n=0
pids=(); names=(); wants=(); nots=()

# start NAME WANT NOT -- command...   WANT must appear in the output, NOT (if given) must not
start() {
    local name=$1 want=$2 not=$3; shift 4
    n=$((n + 1))
    ( "$@" > "$OUT/$n.log" 2>&1 ) &
    pids+=($!); names+=("$name"); wants+=("$want"); nots+=("$not")
}

finish() {
    local i
    for i in "${!pids[@]}"; do
        wait "${pids[$i]}"
        local log="$OUT/$((n - ${#pids[@]} + i + 1)).log" ok=1
        grep -q -- "${wants[$i]}" "$log" || ok=0
        [ -n "${nots[$i]}" ] && grep -q -- "${nots[$i]}" "$log" && ok=0
        if [ $ok = 1 ]; then pass=$((pass + 1)); printf 'PASS  %s\n' "${names[$i]}"
        else fail=$((fail + 1)); printf 'FAIL  %s   (wanted "%s"; see %s)\n' "${names[$i]}" "${wants[$i]}" "$log"; fi
    done
    pids=(); names=(); wants=(); nots=()
}

LOCKED='horizontal locked.*vertical locked.*color on'

# --- headless boots: every machine, with a pin-level slice in every frame and one that used to hang
for m in "--800" "--xl" "--xe" "--xe --pal"; do
    for slice in 0 1000 2000 2114; do
        start "boot $m, pin slice $slice" "Ready" "" -- env A800HW_PIN_SLICE=$slice $BIN $m --headless 300 --text
    done
done
start "boot --xe at pin level" "Ready" "" -- $BIN --xe --no-fast --headless 300 --text
# a pulled extended-bank DRAM costs the banks its data bit and nothing else: pulled while the fast
# path runs (the fast path's RAM must go back to the chips that stay), and pulled at power-on (a
# program still loads into main memory)
xbank=$'? "BANK";:POKE 54017,225:POKE 16384,255:? PEEK(16384):POKE 54017,253\n'
start "130XE, bank DRAM U28 pulled while running: banks lose bit 2" "BANK251" "" -- env A800HW_TYPE="$xbank" $BIN --xe --headless 1200 --at 100:U28:removed --text
start "130XE, bank DRAM U28 pulled at power-on: a program loads" "HELLO FROM" "BOOT ERROR" -- $BIN --xe --headless 300 --fault U28:removed --text carts/hello800.xex
# the stock build of U34/U35: Atari's C025953 latches HALT itself, U35 is not fitted
start "130XE with the custom EMMU boots at pin level" "Ready" "" -- $BIN --xe --emmu custom --no-fast --headless 300 --text
start "130XE with the custom EMMU banks memory" "BANK255" "" -- env A800HW_TYPE="$xbank" $BIN --xe --emmu custom --headless 1200 --text
finish

# --- the television on the RF cable and on the monitor jack
for m in "--800" "--xl" "--xe"; do
    start "TV over RF, $m" "$LOCKED" "" -- $BIN $m --headless 200 --tv-shot "$OUT/tv$n.png"
    start "TV on the monitor jack, $m" "$LOCKED" "" -- $BIN $m --headless 200 --tv-monitor --tv-shot "$OUT/tvm$n.png"
done
# wrong looks wrong: with the video cable out, in the other jack, or the set off, there is no picture
start "TV with its video cable unplugged has no picture" "NOT locked.*ROLLING.*color killed" "$LOCKED" -- $BIN --xl --headless 200 --tv-cable none --tv-shot "$OUT/tvnone.png"
start "TV on the antenna input, cable in the monitor jack" "NOT locked.*ROLLING" "$LOCKED" -- $BIN --xl --headless 200 --tv-cable monitor --tv-shot "$OUT/tvwrong.png"
start "TV switched off" "NOT locked.*ROLLING" "$LOCKED" -- $BIN --xl --headless 200 --tv-off --tv-shot "$OUT/tvoff.png"
start "PAL 130XE on a PAL set" "$LOCKED" "" -- $BIN --xe --pal --tv pal --headless 200 --tv-shot "$OUT/tvp.png"
start "PAL 130XE on an NTSC set has no color" "TV (" "color on" -- $BIN --xe --pal --tv ntsc --headless 200 --tv-shot "$OUT/tvx.png"
finish

# --- booting a real disk from the 810 over the SIO cable, on every machine, with pin-level slices.
# The disk is never made up: A800HW_DISK names a real image and A800HW_DISK_EXPECT text it shows.
if [ -n "${A800HW_DISK:-}" ] && [ -f "${A800HW_DISK:-}" ] && [ -n "${A800HW_DISK_EXPECT:-}" ]; then
    for m in "--800" "--xl" "--xe"; do
        for slice in 0 1000 2000; do
            if [ "$m" = "--800" ] && [ "$slice" = 0 ]; then     # the same boot with the flux model off
                start "810 boots the disk handed bytes (--no-flux), $m" "$A800HW_DISK_EXPECT" "" -- \
                    $BIN $m --no-flux --headless 1400 --nobasic --text "$A800HW_DISK"
                start "810 reads the disk as flux, $m" "810 flux: [0-9][0-9][0-9][0-9][0-9][0-9]* read pulses" "" -- \
                    $BIN $m --headless 1400 --nobasic --regs --text "$A800HW_DISK"
            fi
            if [ "$m" = "--xl" ] && [ "$slice" = 0 ]; then      # write, then read back what was written
                for fx in "" "--no-flux"; do
                    start "810 saves a program and runs it back off the disk${fx:+ ($fx)}" "ABCD" "" -- \
                        env A800HW_TYPE=$'10 ?"AB";"CD"\nSAVE "D:T"\n~~~~~~~~~~~~~~~~~~~~~~~~~NEW\nRUN "D:T"\n' A800HW_TYPE_AT=1400 \
                        $BIN $m $fx --headless 5500 --text "$A800HW_DISK"
                done
            fi
            if [ "$m" = "--800" ]; then     # no cartridge: DOS comes up in its own menu
                start "810 boots the disk, $m, pin slice $slice" "$A800HW_DISK_EXPECT" "" -- \
                    env A800HW_PIN_SLICE=$slice $BIN $m --headless 1400 --nobasic --text "$A800HW_DISK"
            else                            # BASIC is built in: DOS loads under it, and DOS<RETURN> calls it up
                start "810 boots the disk, $m, pin slice $slice" "$A800HW_DISK_EXPECT" "" -- \
                    env A800HW_PIN_SLICE=$slice A800HW_TYPE=$'DOS\n' A800HW_TYPE_AT=1400 \
                    $BIN $m --headless 2400 --text "$A800HW_DISK"
            fi
        done
    done
    finish
else
    fail=$((fail + 1))
    echo "FAIL  disk boots not run: set A800HW_DISK to a real disk image and A800HW_DISK_EXPECT to text it shows"
fi

# --- booting real disks from an Atari 1050 running its own firmware: single density (DOS 2.0S)
# and enhanced density (DOS 2.5), and a program saved and run back off each. The ROM is the
# owner's (A800HW_1050_ROM, 4096 bytes, never in the repository); the disks are real images with
# text each shows: A800HW_1050_DISK_SD/_SD_EXPECT and A800HW_1050_DISK_ED/_ED_EXPECT.
if [ -n "${A800HW_1050_ROM:-}" ] && [ -f "${A800HW_1050_ROM:-}" ] && [ -f "${A800HW_1050_DISK_SD:-}" ] && [ -n "${A800HW_1050_DISK_SD_EXPECT:-}" ] \
        && [ -f "${A800HW_1050_DISK_ED:-}" ] && [ -n "${A800HW_1050_DISK_ED_EXPECT:-}" ]; then
    for d in SD ED; do
        img=A800HW_1050_DISK_$d; exp=A800HW_1050_DISK_${d}_EXPECT
        start "1050 boots the $d disk, --800" "${!exp}" "" -- $BIN --800 --1050 --headless 1600 --nobasic --text "${!img}"
        start "1050 boots the $d disk, --xl" "${!exp}" "" -- \
            env A800HW_TYPE=$'DOS\n' A800HW_TYPE_AT=1600 $BIN --xl --1050 --headless 2600 --text "${!img}"
        start "1050 saves a program on the $d disk and runs it back" "ABCD" "" -- \
            env A800HW_TYPE=$'10 ?"AB";"CD"\nSAVE "D:T"\n~~~~~~~~~~~~~~~~~~~~~~~~~NEW\nRUN "D:T"\n' A800HW_TYPE_AT=1400 \
            $BIN --xl --1050 --headless 5500 --text "${!img}"
    done
    finish
else
    fail=$((fail + 1))
    echo "FAIL  1050 disk boots not run: set A800HW_1050_ROM to the drive's ROM image, A800HW_1050_DISK_SD/ED to real SD and ED disk images and A800HW_1050_DISK_SD_EXPECT/ED_EXPECT to text each shows"
fi

# Apple II Plus, from the machine catalog. The ROMs load from the owner's files, never from the
# repository. The disk is a real DOS 3.3 System Master, never made up.
A2_ROMS=/home/user/dev/research/references/apple2/roms
export A800HW_A2_ROM=${A800HW_A2_ROM:-$A2_ROMS/apple2plus_system.rom} A800HW_A2_CHARGEN=${A800HW_A2_CHARGEN:-$A2_ROMS/apple2plus_chargen.rom}
export A800HW_A2_P5=${A800HW_A2_P5:-$A2_ROMS/disk2_p5.rom} A800HW_A2_P6=${A800HW_A2_P6:-$A2_ROMS/disk2_p6.rom}
if [ -f "$A800HW_A2_ROM" ] && [ -f "$A800HW_A2_CHARGEN" ]; then
    start "Apple II Plus boots to Applesoft" "APPLE \]\[" "" -- $BIN --apple2 --headless 300 --text
    start "Apple II Plus runs BASIC" "^  HI 3" "" -- \
        env A800HW_TYPE=$'10 FOR I=1 TO 3:PRINT "HI ";I:NEXT\nRUN\n' $BIN --apple2 --headless 600 --text
else
    echo "FAIL  Apple II tests not run: set A800HW_A2_ROM and A800HW_A2_CHARGEN to the II Plus ROM files"
    fail=$((fail + 1))
fi
if [ -n "${A800HW_A2_DISK:-}" ] && [ -f "${A800HW_A2_DISK:-}" ] && [ -f "$A800HW_A2_ROM" ] && [ -f "$A800HW_A2_CHARGEN" ] \
        && [ -f "$A800HW_A2_P5" ] && [ -f "$A800HW_A2_P6" ]; then
    start "Disk II boots DOS 3.3 through the P6 PROM" "DOS VERSION 3.3" "" -- \
        $BIN --apple2 --headless 900 --text "$A800HW_A2_DISK"
    start "Disk II saves a program and runs it back off the disk" "^  ABCD" "I/O ERROR" -- \
        env A800HW_TYPE=$'NEW\n10 PRINT "AB";"CD"\nSAVE T\n~~~~~~~~~~NEW\nRUN T\n' A800HW_TYPE_AT=700 \
        $BIN --apple2 --headless 2400 --text "$A800HW_A2_DISK"
else
    echo "FAIL  Disk II tests not run: set A800HW_A2_DISK to a real DOS 3.3 System Master image (and the ROM files, with A800HW_A2_P5 and A800HW_A2_P6)"
    fail=$((fail + 1))
fi
finish

# --- FujiNet over the SIO cable (needs the internet)
if [ -z "${SMOKE_NO_NET:-}" ]; then
    for m in "--800" "--xl" "--xe"; do
        start "FujiNet CONFIG, $m" "fujinet.online" "" -- $BIN $m --headless 1500 --nobasic --no-drive --fujinet --text
    done
    finish
fi

# Paste types on the keyboard and waits for each key to be taken; copy reads the screen back.
# The listing that comes back must be the text that went in, wrapped line and all.
pastecopy() { # name, machine flags
    local log="$OUT/paste$(tr -d ' -' <<< "$2").log"
    local prog=$'10 REM aaa BBB lower "Mixed" ^ [x] ??\r\n20 FOR I=1 TO 3:PRINT "HELLO, WORLD!!";I;I*I;" ZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZZ":NEXT I\n30 PRINT "{^A}{^B}oo":END\n'
    A800HW_PASTE="$prog"$'LIST\n' A800HW_COPY=1 $BIN $2 --headless 2400 > "$log" 2>&1
    if [ "$(sed -n '/^LIST$/,$p' "$log" | sed -n '2,4p')" = "$(tr -d '\r' <<< "$prog" | sed -n '1,3p')" ] && grep -q "^paste: finished" "$log"
    then pass=$((pass + 1)); printf 'PASS  %s\n' "$1"
    else fail=$((fail + 1)); printf 'FAIL  %s   (see %s)\n' "$1" "$log"; fi
}
pastecopy "paste a program into the 800 and copy the listing back unchanged" "--800"
pastecopy "paste a program into the 800XL and copy the listing back unchanged" "--xl"
pastecopy "paste a program into the 130XE and copy the listing back unchanged" "--xe"

# --- the web bench, the build people run: each machine and standard with one set cabled boots to
# READY and keeps up with real time (tools/web_check.mjs; SMOKE_MIN_SPEED percent, default 90,
# over at least 10 s of simulated time on one thread). Each of its checks counts here.
if command -v node > /dev/null && { command -v emcc > /dev/null || [ -x /usr/lib/emscripten/emcc ]; }; then
    log="$OUT/web.log"
    if WEB_ENV=node WEB_THREADS=0 WEB_OUT="$OUT/web" WEB_BUILD="$OUT/web-obj" tools/build_web.sh > "$OUT/web-build.log" 2>&1; then
        SMOKE_MIN_SPEED="${SMOKE_MIN_SPEED:-90}" node tools/web_check.mjs "$OUT/web/fujibench.mjs" > "$log" 2>&1
        while read -r word what; do
            case "$word" in
                pass) pass=$((pass + 1)); printf 'PASS  web bench: %s\n' "$what" ;;
                FAIL) fail=$((fail + 1)); printf 'FAIL  web bench: %s   (see %s)\n' "$what" "$log" ;;
            esac
        done < "$log"
        grep -q "check(s) failed\|all checks passed" "$log" || { fail=$((fail + 1)); echo "FAIL  web bench check did not finish (see $log)"; }
    else
        fail=$((fail + 1)); echo "FAIL  web bench build failed (see $OUT/web-build.log)"
    fi
else
    fail=$((fail + 1)); echo "FAIL  web bench tests not run: they need node and emcc"
fi

echo "Summary: $pass passed, $fail failed (logs in $OUT)"
exit $fail
