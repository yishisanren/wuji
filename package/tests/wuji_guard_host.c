// cc -Wall -Wextra -Werror -o /tmp/guard package/tests/wuji_guard_host.c && /tmp/guard
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
void IODelay(unsigned us) {(void)us;}
#include "../BootResetCore.h"
static uint64_t now;
static uint64_t clock_now(void) {return now;}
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
  unsigned over = 0;
  now = 10 * hz; assert(!br_guard_set(at, &over, BR_GUARD_USB, 90 * hz, clock_now));
  now = 99 * hz; assert(!br_guard_over(at, &over, clock_now) && !br_guard_set(at, &over, BR_GUARD_USB, 0, clock_now));     // disarmed in time
  now = 200 * hz; assert(!br_guard_over(at, &over, clock_now));
  assert(!br_guard_set(at, &over, BR_GUARD_USB, 100 * hz, clock_now) && !br_guard_set(at, &over, BR_GUARD_USER, 700 * hz, clock_now));
  now = 300 * hz; assert(br_guard_set(at, &over, BR_GUARD_USB, 0, clock_now) == BR_GUARD_OVER);      // late, though nobody has looked yet
  assert(over && at[BR_GUARD_USB] == BR_GUARD_LATCHED && br_guard_over(at, &over, clock_now));
  for (unsigned i = 0; i < BR_GUARDS; i++)                                                         // and then for every guard, armed or not
    assert(br_guard_set(at, &over, i, 0, clock_now) == BR_GUARD_OVER && br_guard_set(at, &over, i, 999 * hz, clock_now) == BR_GUARD_OVER);
  assert(!br_guard_sleep_ms(at, now, hz));
  uint64_t none[BR_GUARDS] = {0};                                                                  // asked for: the same without any guard
  assert(br_guard_set(none, &over, BR_GUARD_USB, hz, clock_now) == BR_GUARD_OVER && !none[BR_GUARD_USB]);
  assert(BR_GUARD_USER == 0 && BR_GUARD_DEADMAN == 6);                                              // BootDiagExport.c has the numbers
  puts("guard: ok");
}
