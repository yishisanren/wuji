// cc -Wall -Wextra -Werror -o /tmp/guard package/tests/wuji_guard_host.c && /tmp/guard
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
void IODelay(unsigned us) {(void)us;}
#include "../BootResetCore.h"
int main(void) {
  uint64_t at[BR_GUARDS] = {0};
  const uint64_t hz = 24000000;
  assert(br_guard_sleep_ms(at, 5, hz) == 10000);
  at[BR_GUARD_USB] = 100 * hz;
  assert(br_guard_sleep_ms(at, 1 * hz, hz) == 10000);
  assert(br_guard_sleep_ms(at, 97 * hz, hz) == 3001);
  assert(br_guard_sleep_ms(at, 100 * hz - 1, hz) == 1);      // never 0 before its time
  assert(br_guard_sleep_ms(at, 100 * hz, hz) == 0);
  assert(br_guard_sleep_ms(at, 5000 * hz, hz) == 0);
  at[BR_GUARD_USER] = 50 * hz;                               // the first counts, whichever it is
  assert(br_guard_sleep_ms(at, 49 * hz, hz) == 1001 && br_guard_first(at) == 50 * hz);
  at[BR_GUARD_USER] = 0;                                     // disarming one leaves the other
  assert(br_guard_sleep_ms(at, 97 * hz, hz) == 3001);
  at[BR_GUARD_USB] = 0;
  assert(br_guard_sleep_ms(at, 5000 * hz, hz) == 10000);
  assert(!br_guard_set(at, BR_GUARD_USB, 10 * hz, 100 * hz) && !br_guard_out(at, 99 * hz));
  assert(!br_guard_set(at, BR_GUARD_USB, 99 * hz, 0) && !br_guard_out(at, 200 * hz));      // disarmed in time
  assert(!br_guard_set(at, BR_GUARD_USB, 200 * hz, 300 * hz) && !br_guard_set(at, BR_GUARD_USER, 200 * hz, 900 * hz));
  assert(br_guard_set(at, BR_GUARD_USB, 300 * hz, 0) == BR_GUARD_OVER);                    // late, though nobody has looked yet
  assert(br_guard_out(at, 300 * hz) && at[BR_GUARD_USB] == BR_GUARD_LATCHED && br_guard_out(at, 301 * hz));
  for (unsigned i = 0; i < BR_GUARDS; i++)                                                // and then for every guard, armed or not
    assert(br_guard_set(at, i, 301 * hz, 0) == BR_GUARD_OVER && br_guard_set(at, i, 301 * hz, 999 * hz) == BR_GUARD_OVER);
  assert(!br_guard_sleep_ms(at, 301 * hz, hz));
  puts("guard: ok");
}
