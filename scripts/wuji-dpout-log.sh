#!/bin/bash
# On the tablet, as root, started before kern.wuji_dpout is written to: nohup bash wuji-dpout-log.sh > /dev/null 2>&1 &
# What kern.wuji_dpout and the port's plug say, once a second, in a file of its own and on the disk each time: the computer's cable is out meanwhile.
# Ends when what was under way is over or sealed, when there is no such sysctl (no wuji-dp, not root), or after 20 minutes, as with the automatic one (6). wuji-dpout-log.sh [DIRECTORY]
dir=${1:-/private/var/ngpu/dpout}; mkdir -p "$dir" || exit 1
file=$dir/$(date +%m%d-%H%M%S).txt last='' busy=0
echo "$file"
for ((i = 0; i < 1200; i++)); do
  text=$(sysctl -n kern.wuji_dpout 2>&1; sysctl -n kern.wuji_dp 2>&1 | grep '^link')
  now=$(sed 's/ guard=[0-9]*//' <<< "$text")
  if [ "$now" != "$last" ]; then printf '=== %s\n%s\n' "$(date +%T)" "$text"; else echo "$(date +%T) $(grep -o 'guard=[0-9]*' <<< "$text")"; fi >> "$file"
  sync
  last=$now
  case $now in state=off*) ((busy)) && break;; state=sealed*) break;; state=*) busy=1;; *) head -1 <<< "$now"; break;; esac
  sleep "${STEP:-1}"
done
echo "=== $(date +%T) end" >> "$file"; sync
