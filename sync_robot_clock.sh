#!/bin/bash
# PC. Sets each robot's clock to this PC's clock (the lab has no time server the robots reach, so
# their clocks drift hours apart and have gone backwards between days: runs got the wrong date and
# run_slam.sh once packed the day before's planner log). Run it at the start of every lab day,
# before starting the robots. Asks for each robot's sudo password.
#
#   ./sync_robot_clock.sh jetson1@192.168.1.132 jetson2@192.168.1.133
#
# The PC's time is read when ssh starts; the robot adds the seconds it spent waiting for the
# password, so the result is within about a second. It prints each clock's offset before and after.
if [ $# -eq 0 ] || [[ "$1" == -h || "$1" == --help ]]; then awk 'NR>1{if(!/^#/)exit; sub(/^# ?/,""); print}' "$0"; exit 0; fi

offset() {   # robot clock minus PC clock, in seconds
    local t0 r t1
    t0=$(date +%s.%N); r=$(ssh -o ConnectTimeout=5 "$1" 'date +%s.%N') || return 1; t1=$(date +%s.%N)
    python3 -c "print(f'{$r - ($t0 + $t1) / 2:+.1f}')"
}
for host in "$@"; do
    echo "== $host"
    before=$(offset "$host") || { echo "   cannot reach $host"; continue; }
    echo "   clock offset before: $before s"
    # $(date +%s) is filled in here, on the PC; \$SECONDS counts on the robot from the moment its shell
    # started (so the time spent typing the password is added back).
    ssh -t "$host" "sudo -v && sudo date -s @\$(( $(date +%s) + \$SECONDS )) >/dev/null && echo '   set'"
    echo "   clock offset after:  $(offset "$host") s"
done
