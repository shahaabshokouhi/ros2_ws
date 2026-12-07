#!/bin/bash
# Robot. Sets this robot's clock. Run it on each robot at the start of every lab day, before
# building or starting a run (its clock drifts hours off between days and has gone backwards:
# runs got the wrong date, run_slam.sh once packed the day before's planner log, and a clock that
# jumps back after a build makes make skip changed files). Asks for the sudo password.
#
#   ./set_clock.sh                          # NTP if it gets through, else the time of a web server
#   ./set_clock.sh "2026-12-07 14:05:30"    # no internet: set it by hand (local time)
#
# The web-server time (HTTP Date header, plain http so a wrong clock cannot fail a certificate
# check) is good to about a second, which is all the run records need; the Vicon comparison
# estimates the robot-to-PC offset from the data anyway.
if [[ "${1:-}" == -h || "${1:-}" == --help ]]; then awk 'NR>1{if(!/^#/)exit; sub(/^# ?/,""); print}' "$0"; exit 0; fi
show() { echo "   robot clock: $(date '+%Y-%m-%d %H:%M:%S %Z')"; }
echo "== $(hostname)"; show
sudo -v || exit 1

if [ $# -ge 1 ]; then
    sudo date -s "$1" >/dev/null && echo "   set by hand"; show; exit 0
fi

# 1. NTP (timesyncd). Often blocked on campus networks; give it 15 s.
sudo timedatectl set-ntp true 2>/dev/null
for _ in $(seq 15); do
    if [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ]; then
        echo "   synchronized by NTP"; show; exit 0
    fi
    sleep 1
done

# 2. A web server's Date header.
for url in http://www.google.com http://www.cloudflare.com http://example.com; do
    d=$(curl -sI --max-time 5 "$url" 2>/dev/null | tr -d '\r' | awk -F': ' 'tolower($1)=="date"{print $2; exit}')
    if [ -n "$d" ]; then
        sudo date -s "$d" >/dev/null && echo "   set from $url ($d)"; show; exit 0
    fi
done
echo "!! no time source reached. Set it by hand from the PC's clock:  ./set_clock.sh \"YYYY-MM-DD HH:MM:SS\""
exit 1
