#!/bin/bash
# Runs the Switch 2 controller tests on a PC; no Switch toolchain needed. Usage: tests/run_tests.sh
set -e
cd "$(dirname "$0")"; S=../mc_mitm/source/switch2; T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
# The manager's own includes are replaced by the shim.
grep -v '#include' $S/switch2_manager.hpp > $T/manager_header.inc
grep -v '#include' $S/switch2_manager.cpp > $T/manager_under_test.inc
g++ -std=c++20 -Wall -Wextra -fsanitize=address,undefined -I$S switch2_protocol_test.cpp $S/switch2_protocol.cpp -o $T/protocol && $T/protocol "$@"
H=../mc_mitm/source/hid_mitm
g++ -std=c++20 -Wall -Wextra -fsanitize=address,undefined -I$S switch2_vibration_test.cpp $S/switch2_vibration.cpp $S/switch2_protocol.cpp -o $T/vibration && $T/vibration
g++ -std=c++20 -O1 -g -D__SWITCH__ -w -fpermissive -fsanitize=undefined -fno-sanitize=alignment -Ishim -I../lib/libnx/nx/include -I$S -I$H switch2_motion_test.cpp $S/switch2_motion.cpp $H/hid_shared_memory_copy.cpp -pthread -o $T/motion && $T/motion "$@"
g++ -std=gnu++23 -g -D__SWITCH__ -w -fpermissive -fsanitize=address,undefined -fno-sanitize=alignment -Ishim -I$T -I../lib/libnx/nx/include -I$S -I. switch2_simulation.cpp $S/switch2_protocol.cpp $S/switch2_motion.cpp $S/switch2_vibration.cpp -o $T/sim
n=0; failed=0
while true; do rc=0; $T/sim $n $VERBOSE || rc=$?; [ $rc = 99 ] && break; [ $rc = 0 ] && echo "  ok" || failed=1; n=$((n+1)); done
exit $failed
