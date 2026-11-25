#!/bin/sh
# rtf_check.sh — Gazebo real-time factor from /stats (read-only; changes nothing).
#
# Usage (host or container):   noc/experiments/rtf_check.sh [N]      (default N = 20)
#   host:      runs `docker exec tk3lab gz topic -e -t /stats -n N`
#   container: runs `gz topic -e -t /stats -n N` directly (detected by /.dockerenv)
# Host detection does NOT use `command -v gz`: a host gz (e.g. ROS jazzy gz_tools_vendor) is not
# on the container's gz-transport network and waits forever. Both paths have a 30 s timeout.
#
# /stats comes once per physics iteration (2 ms of sim time in the noc worlds), so N = 20
# covers ~40 ms. Use N = 2500 for ~5 s. Printed:
#   inst  mean / min / max of the per-message real_time_factor field
#   window  (sim_time_last - sim_time_first) / (real_time_last - real_time_first)
# Python equivalent used by the flight scripts: noc/common/rtf.py.

N=${1:-20}
CONTAINER=${CONTAINER:-tk3lab}

if [ -f /.dockerenv ]; then
    CMD="timeout 30 gz topic -e -t /stats -n $N"
else
    CMD="timeout 30 docker exec $CONTAINER gz topic -e -t /stats -n $N"
fi

$CMD | awk -v n_req="$N" '
    /^sim_time/  { blk = "sim";  next }
    /^real_time / || /^real_time\{/ || /^real_time {/ { blk = "real"; next }
    /^[ \t]*sec:/  { v = $2; if (blk == "sim") ss = v; else if (blk == "real") rs = v; next }
    /^[ \t]*nsec:/ { v = $2 * 1e-9
                     if (blk == "sim")  { st = ss + v; if (!have_s0) { s0 = st; have_s0 = 1 }; s1 = st }
                     if (blk == "real") { rt = rs + v; if (!have_r0) { r0 = rt; have_r0 = 1 }; r1 = rt }
                     next }
    /^}/ { blk = ""; next }
    /^real_time_factor:/ {
        x = $2 + 0; n++; sum += x
        if (n == 1 || x < mn) mn = x
        if (n == 1 || x > mx) mx = x
    }
    END {
        if (n == 0) { print "rtf_check: no real_time_factor in /stats output (is the simulation running?)" > "/dev/stderr"; exit 1 }
        printf "messages  %d (requested %d)\n", n, n_req
        printf "inst RTF  mean %.4f  min %.4f  max %.4f\n", sum / n, mn, mx
        if (r1 > r0) printf "window RTF %.4f over %.3f s sim / %.3f s real\n", (s1 - s0) / (r1 - r0), s1 - s0, r1 - r0
    }'
