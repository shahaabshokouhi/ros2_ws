#!/bin/bash
# PC. Sets each robot's clock to this PC's clock, to a few milliseconds (the lab has no time server
# the robots reach, so their clocks drift hours apart and have gone backwards between days: runs got
# the wrong date and run_slam.sh once packed the day before's planner log). Run it at the start of
# every lab day, before starting the robots. Asks for each robot's sudo password (and for its login
# password too unless ssh-copy-id was done).
#
#   ./sync_robot_clock.sh jetson1@192.168.1.132 jetson2@192.168.1.133
#
# The lab PC cannot pull (no internet on the lab router), but the robots carry the current copy:
#   scp jetson1@192.168.1.132:ros2_ws/sync_robot_clock.sh /tmp/ && /tmp/sync_robot_clock.sh ...
#
# How: the sudo password is typed here first, then one ssh session runs a short script on the
# robot. Once sudo is unlocked the robot asks this PC for its time and sets its clock to that time
# plus half the round trip, like one NTP exchange; it reports its offset before and after the same
# way. Typing passwords takes no part in it. (The old way read the PC's time when ssh started, so
# the time spent typing passwords was lost: the robots ended about 2.5 s behind on 11 Dec 2026.)
# DRY_RUN=1: only measure the offsets, change nothing (no sudo password needed).
if [ $# -eq 0 ] || [[ "$1" == -h || "$1" == --help ]]; then awk 'NR>1{if(!/^#/)exit; sub(/^# ?/,""); print}' "$0"; exit 0; fi

# Runs on the robot. Reads the sudo password, then the PC's answers (one line each) on stdin;
# writes requests and results on stdout. ask: one exchange -> "ta tb pc" (robot send/receive times,
# the PC's time in between).
REMOTE='
dry=$1
exec 3>&1                                     # requests go to the PC even from inside $(...)
IFS= read -r pw
if [ "$dry" != 1 ]; then
    printf "%s\n" "$pw" | sudo -S -p "" -v 2>/dev/null || { echo "FAIL wrong sudo password"; exit 1; }
fi
unset pw
ask() { local ta tb pc; ta=$(date +%s.%N); echo ASK >&3; IFS= read -r pc; tb=$(date +%s.%N); echo "$ta $tb $pc"; }
off() { awk -v a="$1" -v b="$2" -v p="$3" "BEGIN{printf \"%+.3f s (round trip %.0f ms)\", (a+b)/2-p, 1000*(b-a)}"; }
echo "BEFORE $(off $(ask))"
if [ "$dry" != 1 ]; then
    read -r ta tb pc <<< "$(ask)"
    t=$(awk -v a="$ta" -v b="$tb" -v p="$pc" -v n="$(date +%s.%N)" "BEGIN{printf \"%.6f\", p+(b-a)/2+(n-b)}")
    sudo -n date -s "@$t" >/dev/null || { echo "FAIL date -s"; exit 1; }
    echo "AFTER $(off $(ask))"
fi
echo DONE
'

for host in "$@"; do
    echo "== $host"
    pw=
    [ "${DRY_RUN:-0}" = 1 ] || { read -r -s -p "   sudo password on $host: " pw; echo; }
    coproc R { ssh -o ConnectTimeout=5 "$host" "bash -c $(printf %q "$REMOTE") _ ${DRY_RUN:-0}" 2>&1; }
    exec {rd}<&"${R[0]}" {wr}>&"${R[1]}"       # kept open after the coprocess ends
    printf '%s\n' "$pw" >&$wr
    pw=
    ok=0
    while IFS= read -r line <&$rd; do
        case "$line" in
            ASK)     date +%s.%N >&$wr ;;
            BEFORE*) echo "   clock offset before: ${line#BEFORE }" ;;
            AFTER*)  echo "   clock offset after:  ${line#AFTER }" ;;
            FAIL*)   echo "   !! ${line#FAIL }" ;;
            DONE)    ok=1 ;;
            *)       echo "   $line" ;;
        esac
    done
    wait "$R_PID" 2>/dev/null
    exec {rd}<&- {wr}>&-
    [ $ok = 1 ] || echo "   !! $host: not done (cannot reach it, or it stopped early)"
done
