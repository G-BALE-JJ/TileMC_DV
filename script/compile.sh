#!/usr/bin/env bash
set -euo pipefail
export VCS_TARGET_ARCH=linux64
unset VCS_ARCH_OVERRIDE
PROJECT_ROOT=$(pwd)
TC_DUMP="$PROJECT_ROOT/tc_dump"
mkdir -p "$TC_DUMP/build/vcs" "$TC_DUMP/log"
debug_options=()
if [[ ${dump:-0} == 1 ]]; then
    debug_options=(-debug_access+all -kdb +define+TILEMC_FSDB)
fi
read -r -a extra_compile_options <<< "${VCS_OPTS:-}"
vcs -full64 -sverilog -ntb_opts uvm-1.2 \
    "${debug_options[@]}" \
    "${extra_compile_options[@]}" \
    -timescale=1ns/1ps \
    '+define+SFU_LUT0_FILE="'"$PROJECT_ROOT"'/src/sfu/lookup0.mem"' \
    '+define+SFU_LUT1_FILE="'"$PROJECT_ROOT"'/src/sfu/lookup1.mem"' \
    '+define+SFU_LUT2_FILE="'"$PROJECT_ROOT"'/src/sfu/lookup2.mem"' \
    -F vlog/filelist.f \
    -top tilemc_tb -top glbl \
    -Mdir="$TC_DUMP/build/vcs" \
    -o "$TC_DUMP/simv" \
    -l "$TC_DUMP/log/compile.log"
