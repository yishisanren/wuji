#!/bin/bash
# On the tablet, as root; a line for each thing looked at, "good" or "BAD", the last line PASS or FAIL.
#   wuji-dpout-levels.sh            levels 1, 2 (three times) and 3 of kern.wuji_dpout in one go: under a minute, nobody needed, every cable stays as it is
#   wuji-dpout-levels.sh back 2b    after a reservation, once the computer's cable is back: nothing is left over and this level (2b, 4, 5) has passed
# macOS' sysctl does not always fail when a write does: what it prints and what is read afterwards count.
bad=0 text=''
is() { if grep -qE -- "$2" <<< "$text"; then echo "good  $1"; else echo "BAD   $1"; bad=1; fi; }
after() {  # after LEVEL
  for ((i = 0; i < 15; i++)); do text=$(sysctl -n kern.wuji_dpout 2>&1); grep -q '^state=off .* guard=0$' <<< "$text" && break; sleep "${STEP:-1}"; done
  is "$1: over, no reset armed" '^state=off .* guard=0$'
  is "$1: passed" "^state=.* passed=([0-9ab]+ )*$1 "
  is "$1: every register as it was" ' not_restored=0$'
  if grep '^error=' <<< "$text"; then echo "BAD   $1: an error is told"; bad=1; fi
}
over() { echo "$text"; if ((bad)); then echo FAIL; else echo PASS; fi; exit $bad; }

if [ "$1" = back ]; then after "${2:?the level: 2b, 4 or 5}"; over; fi
text=$(sysctl -n kern.wuji_dpout 2>&1)
is 'kern.wuji_dpout is there, nothing under way' '^state=off '
text=$(sysctl -n kern.wuji_usbhost 2>&1)
is 'the watchdog is being served' 'pings [1-9][0-9]* taken, .* last 1?[0-9] s ago'
((bad)) && over
caffeinate -u -t 90 > /dev/null 2>&1 &   # the levels want the built-in screen lit
sleep "${STEP:-1}"
for level in 1 2 2 2 3; do
  before=$bad bad=0
  said=$(sysctl kern.wuji_dpout=$level 2>&1 > /dev/null)
  if [ -n "$said" ]; then echo "BAD   $level: $said"; bad=1; fi
  after "${level/2/2a}"
  ((bad)) && [ "$level" != 1 ] && over   # 2 and 3 do not need the redriver
  ((bad |= before))
done
is '2a: all four rates locked' '^pll two=f '
grep -q '^redriver (NOT known)' <<< "$text" && echo 'LOOK  the redriver is not as Android tunes it: see the document, then kern.wuji_dpout=10'
over
