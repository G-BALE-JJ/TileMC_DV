#!/usr/bin/env bash
set -euo pipefail
export SNPSLMD_LICENSE_FILE="${SNPSLMD_LICENSE_FILE:-27080@localhost.localdomain}"
PROJECT_ROOT=$(pwd)
TC_DUMP="$PROJECT_ROOT/tc_dump"
mkdir -p "$TC_DUMP/log"
test_name=${TEST:-tilemc_smoke_test}
wave_options=()
if [[ ${dump:-0} == 1 ]]; then
    wave_options=("+FSDB=$TC_DUMP/$test_name.fsdb")
fi
"$TC_DUMP/simv" "+UVM_TESTNAME=$test_name" +UVM_VERBOSITY=UVM_LOW \
    "${wave_options[@]}" -l "$TC_DUMP/log/$test_name.log"
