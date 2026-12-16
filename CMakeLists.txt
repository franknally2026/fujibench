# fujibench - the command-line program: the simulator run headless, for tests and tools.
#
#   cmake -G Ninja -B build && ninja -C build             writes ./fujibench
#
# The bench to use by hand is the page in ui/, over the simulator built as WebAssembly by
# tools/build_web.sh (not by this file).

cmake_minimum_required(VERSION 3.20)
project(fujibench C)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_C_FLAGS_RELEASE "-O3 -DNDEBUG")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(CheckIPOSupported)
check_ipo_supported(RESULT HAVE_LTO OUTPUT LTO_ERR LANGUAGES C)

set(SIM_SRC
  src/net_sim.c src/chips/ic_models.c src/chips/ic_models_xl.c src/chips/ic_models_a2.c src/blocks/apple2/apple2.c src/blocks/disk2_card/disk2_card.c src/blocks/disk2_drive/disk2_drive.c src/blocks/floppy525/floppy525.c src/apple2_bench.c src/flux.c src/paste.c src/analog.c src/blocks/atari800/atari800.c
  src/blocks/atari800/atari800_board_data.c src/blocks/atari800/atari800xl_board_data.c
    src/blocks/atari800/atari130xe_board_data.c src/d810_board_data.c src/blocks/fujinet/board_data.c
  src/bench.c src/sio_cable.c
  src/chips/antic.c src/chips/gtia.c src/chips/pokey.c src/chips/pia6520.c
  src/cartridge.c src/drive810.c src/drive810_board.c src/chips/fd1771.c src/chips/riot6532.c
  src/png_out.c src/chips/chips_impl.c
  src/diskimage/atr.c src/diskimage/atr_flux.c src/chips/wd1772.c
  src/blocks/fujinet/esp32.c src/blocks/fujinet/fujinet.c src/tnfs.c src/fn_netio.c src/a850.c src/logic.c
  roms/altirraos_800.c roms/altirraos_xl.c roms/altirra_basic.c roms/fuji_basic.c roms/drive810_fw.c roms/fujinet_autorun.c)
set(APP_SRC
  src/main.c src/tv.c src/vidout.c src/graph/graph.c src/graph/state.c src/net_sim_state.c src/blocks/cart/cart.c firmware/cart/mapper.c src/bench_cart.c src/bench_fujinet.c src/bench_drive.c src/blocks/atari810/atari810.c src/blocks/monitor/monitor.c src/bench_monitor.c
  src/blocks/joystick/joystick.c src/bench_joystick.c src/blocks/atari_9vac/atari_9vac.c src/chips/reg78xx.c
  src/bench_1050.c src/blocks/atari1050/atari1050.c src/blocks/atari1050/drive1050.c src/chips/wd279x.c
  src/blocks/atari1050/chain1050.c src/blocks/atari1050/rw1050.c src/blocks/tm50/tm50.c src/blocks/ua733/ua733.c
  src/blocks/ne592/ne592.c src/chips/vidamp.c src/chips/ca3086_analog.c src/blocks/sn74221/sn74221.c
  src/blocks/sn74123/sn74123.c src/blocks/ttl/ttl.c src/blocks/lm311/lm311.c src/blocks/sn7474/sn7474.c
  src/blocks/ttl7400/ttl7400.c src/blocks/sn7402/sn7402.c)

add_executable(fujibench ${SIM_SRC} ${APP_SRC})
target_include_directories(fujibench PRIVATE src src/chips roms firmware/cart)
target_compile_options(fujibench PRIVATE -g -Wall -Wextra -Wno-unused-parameter)
if(HAVE_LTO)
  set_property(TARGET fujibench PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
endif()

set_target_properties(fujibench PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})
find_package(Threads REQUIRED)
target_link_libraries(fujibench PRIVATE Threads::Threads m)

# VBXE: the Verilog core in vbxe/, run through Verilator. Left out when Verilator is missing
# or with -DVBXE=OFF.
option(VBXE "Build the VBXE core (needs Verilator)" ON)
set(VBXE_CORE_DIR "${CMAKE_SOURCE_DIR}/vbxe" CACHE PATH "VBXE core source")
if(VBXE)
  find_program(VERILATOR_BIN verilator)
  if(VERILATOR_BIN)
    enable_language(CXX)
    find_package(verilator QUIET HINTS $ENV{VERILATOR_ROOT})
  endif()
endif()
if(VBXE AND verilator_FOUND)
  add_library(vbxecore STATIC ${VBXE_CORE_DIR}/capi/vbxe_fpga.cpp)
  target_include_directories(vbxecore PUBLIC ${VBXE_CORE_DIR}/capi)
  target_compile_options(vbxecore PRIVATE -O3)
  verilate(vbxecore PREFIX Vvbxe_top TOP_MODULE vbxe_top
    SOURCES ${VBXE_CORE_DIR}/capi/vbxe_fpga.vlt ${VBXE_CORE_DIR}/rtl/vbxe_top.v
    INCLUDE_DIRS ${VBXE_CORE_DIR}/rtl
    VERILATOR_ARGS -O3 --x-assign fast --x-initial fast --noassert --pins-inout-enables -Wno-fatal
                   -Wno-PROCASSINIT -Wno-UNUSEDSIGNAL +define+VBXE_EXTERNAL_PALETTE
                   -y ${VBXE_CORE_DIR}/rtl)
  target_compile_definitions(fujibench PRIVATE HAVE_VBXE VBXE_PAL_DIR="${VBXE_CORE_DIR}/rtl")
  target_sources(fujibench PRIVATE src/vbxe_board_data.c)
  target_link_libraries(fujibench PRIVATE vbxecore)
  set_target_properties(fujibench PROPERTIES LINKER_LANGUAGE CXX)
elseif(VBXE)
  message(STATUS "Verilator not found: building without the VBXE core")
endif()

# libcurl gives the FujiNet's N: devices HTTP and HTTPS; without it those opens fail.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(CURL QUIET IMPORTED_TARGET libcurl)
  if(CURL_FOUND)
    target_compile_definitions(fujibench PRIVATE HAVE_CURL)
    target_link_libraries(fujibench PRIVATE PkgConfig::CURL)
  endif()
endif()
