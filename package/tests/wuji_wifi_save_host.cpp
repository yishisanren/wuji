// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of what the dark asks of the radio: radioSave() and the loop's line after a parking (WujiWifiProbe.cpp), idleSwitch() (WujiDisplayStandby.cpp),
// cut out as they are by wuji_wifi_quiet_host.py. Every state of the link, the panel and kern.wuji_idle, with every event after it and another after that:
// within a second the station and the PCIe link have been told what they should be, once, and nothing else was said. Table 2 of work/t465/tables.md.
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#define K(s) s
#define CHECK(c) do {if (!(c)) {if (!gBad++) printf("FAIL line %d: %s\n     %s\n", __LINE__, #c, gWhere.c_str());}} while (0)
static unsigned gBad; static std::string gWhere;
static uint64_t gNow = 5000;
extern "C" {volatile uint32_t wuji_wifi_save; int32_t wuji_idle;}
#include "decl.inc"     // the declaration of nw_ath12k_power_save, as the board has it
// the station and the link as they are, and what was said to them
static bool gUp, gDark; static uint32_t gStation, gL1; static int gFound = 1; static unsigned gTold, gTried, gLines, gWakes; static std::string gLine;
extern "C" int nw_ath12k_power_save(uint32_t how) {
  ++gTried; CHECK(gUp); CHECK(!(how & 0xfffd) && ((how & 2) || !how));   // 2 or nothing at all: never 8, never a trial's value without the saving
  if (gFound > 0) {gStation = how; ++gTold;} return gFound;
}
static int wuji_wifi_board_l1(int on) {gL1 = on; return 0;}
static void native_wifi_logf(int, const char *f, ...) {char b[200]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); if (strstr(b, "power save")) {++gLines; gLine = b;}}
static void wuji_cam_stream_dark(bool) {} static void wuji_display_frame() {} static bool wuji_dpu_refresh(bool) {return true;} static void sheng_wifi_wake() {++gWakes;}
#include "idle.inc"     // idleSwitch()
#include "save.inc"     // radioSave()
static uint32_t saving; static uint64_t savingAgain;
static bool gL1Lost;   // PCIe would not leave L1 and the panel was lit in the same moment: nobody asks again (the link's registers are broken then; the health check's business)
enum {kNone, kOk, kOff, kBusyAfter, kBusyAlone, kL1Stays, kParks}; static int gPark; static bool gParkLit;
static void panel(bool dark) {if (dark != gDark) {gDark = dark; idleSwitch(dark);}}
static void linkUp(bool up) {gUp = up; gStation = 0;}                      // begin_attempt() and a closed interface both make it anew
static bool parkIfAsked(bool l1) {                                         // what WujiWifiPark.h's park() leaves behind, by how it ends
  if (!gPark) return false;
  const int how = gPark; gPark = 0; CHECK(gL1Lost || l1 == (gL1 != 0));
  if (l1 && how != kL1Stays) gL1 = 0; if (how == kL1Stays && gParkLit) gL1Lost = true;
  if (gParkLit) panel(false);                                              // somebody has woken the machine meanwhile
  if (how == kOk || how == kOff || how == kBusyAfter) linkUp(false);
  return true;
}
static void round_() {      // one round of the thread's loop
  radioSave(saving, savingAgain, gUp, gNow * 1000000);
#include "park.inc"
}
static uint32_t want(uint32_t idle) {return gUp && gDark && (idle & 2) ? 2 | (idle & 0xffff0000u) : 0;}
static uint32_t wantL1(uint32_t idle) {return gL1Lost ? gL1 : gUp && gDark && (idle & 8);}
static void settle(unsigned step) {for (uint64_t end = gNow + 1000; gNow < end; gNow += step) round_(); round_();}
static const uint32_t kIdle[] = {0, 2, 4, 6, 8, 10, 12, 14, 20, 22, 52, 54, 60, 62, 5u << 16 | 22, 2u << 24 | 1u << 16 | 22, 1u << 28 | 1u << 16 | 22, 5u << 16 | 20, 7u << 28 | 255u << 16 | 14}; constexpr unsigned kIdles = sizeof kIdle / sizeof *kIdle;
// events: 0 nothing, 1 dark, 2 lit, 3 link down, 4 link up, then the parkings from kPark0 on, lit or not at their end, then every value of kern.wuji_idle
constexpr unsigned kPark0 = 5, kParkings = (kParks - 1) * 2, kIdle0 = kPark0 + kParkings, kEvents = kIdle0 + kIdles; static uint64_t gHits[kEvents][4];
static bool event(unsigned e) {   // false: cannot happen in this state
  const int was = gUp * 2 + gDark;
  if (e == 1) panel(true); else if (e == 2) panel(false); else if (e == 3) linkUp(false); else if (e == 4) {if (gUp) return false; round_(); linkUp(true);}   // a join begins in nw_mainline_run(), the end of a step: the loop has read "not up" once
 
  else if (e >= kPark0 && e < kIdle0) {gPark = 1 + (int)(e - kPark0) / 2; gParkLit = (e - kPark0) & 1; if (gPark == kL1Stays) {if (!gL1) {gPark = 0; return false;}}}
  else if (e >= kIdle0) wuji_idle = (int32_t)kIdle[e - kIdle0];
  ++gHits[e][was]; return true;
}
static void start(bool up, bool dark, uint32_t idle) {
  saving = 0; savingAgain = 0; gUp = up; gStation = 0; gL1 = 0; gDark = false; wuji_wifi_save = 0; gPark = 0; gFound = 1; gL1Lost = false; wuji_idle = (int32_t)idle; if (dark) panel(true); settle(1000);
  CHECK(gStation == want(idle) && gL1 == wantL1(idle));
}
int main() {
  uint64_t runs = 0;
  for (unsigned s = 0; s < 4 * kIdles; s++) for (unsigned a = 0; a < kEvents; a++) for (unsigned b = 0; b < kEvents; b++) for (int apart = 0; apart < 2; apart++) {
    char w[160]; snprintf(w, sizeof w, "up %u dark %u idle %#x, events %u then %u%s", s & 1, s >> 1 & 1, kIdle[s / 4], a, b, apart ? "" : " at once"); gWhere = w;
    start(s & 1, s >> 1 & 1, kIdle[s / 4]);
    if (!event(a) || (gPark && !apart)) {if (apart) continue; gPark = 0; continue;}
    if (apart) {const uint32_t before = saving; const unsigned told = gTold, lines = gLines; const bool park = gPark; settle(1000); CHECK(gStation == want((uint32_t)wuji_idle)); CHECK(gL1 == wantL1((uint32_t)wuji_idle));
      if (!park && a != 3 && a != 4) CHECK(gTold - told == ((before ^ want((uint32_t)wuji_idle)) & 0xffff0002u ? 1u : 0u)); CHECK(gLines - lines == gTold - told);}
    if (!event(b)) continue;
    settle(1000); CHECK(gStation == want((uint32_t)wuji_idle)); CHECK(gL1 == wantL1((uint32_t)wuji_idle)); ++runs;
  }
  printf("ok   %llu runs of two events after every state\n", (unsigned long long)runs);
  puts("     hits     link down lit, down dark, up lit, up dark"); static const char *const names[] = {"nothing", "dark", "lit", "link down", "link up"}, *const parks[] = {"", "parked, back", "parked, back, Wi-Fi off", "refused after the radio went off", "refused, network left alone", "refused, PCIe L1 stays"};
  for (unsigned e = 0; e < kEvents; e++) {char n[80]; if (e < kPark0) snprintf(n, sizeof n, "%s", names[e]); else if (e < kIdle0) snprintf(n, sizeof n, "%s%s", parks[1 + (e - kPark0) / 2], (e - kPark0) & 1 ? ", lit by then" : ""); else snprintf(n, sizeof n, "kern.wuji_idle=%#x", kIdle[e - kIdle0]);
    printf("     %-48s %6llu %6llu %6llu %6llu\n", n, (unsigned long long)gHits[e][0], (unsigned long long)gHits[e][1], (unsigned long long)gHits[e][2], (unsigned long long)gHits[e][3]);
    for (int i = 0; i < 4; i++) CHECK(gHits[e][i] || (e == 4 ? i > 1 : e >= kIdle0 - 2 && e < kIdle0 && i < 3));}
  // no station there although the link is up: once a second, no line, nothing taken for told; and once it is there, once
  unsigned cells = 0;
  for (int found : {0, -19}) for (uint32_t from : {4u, 10u, 6u, 5u << 16 | 22u, 8u}) for (uint32_t to : {6u, 4u, 12u, 22u, 2u << 16 | 22u, 10u}) for (int end = 0; end < 3; end++) {
    char w[120]; snprintf(w, sizeof w, "%d stations, idle %#x to %#x, end %d", found, from, to, end); gWhere = w; start(true, true, from); const bool differs = want(from) != want(to); const uint32_t had = gStation;
    gFound = found; wuji_idle = (int32_t)to; unsigned tried = gTried, lines = gLines, told = gTold;
    for (const uint64_t t = gNow + 10000; gNow < t; ++gNow) round_();
    CHECK(gTried - tried == (differs ? 10u : 0u)); CHECK(gLines == lines && gStation == had); CHECK(gL1 == wantL1(to));   // PCIe does not wait for it
    if (end == 0) {gFound = 1; settle(1); CHECK(gStation == want(to) && gTold - told == differs && gLines - lines == differs);}
    if (end == 1) {linkUp(false); settle(1); tried = gTried; settle(1); CHECK(gTried == tried && !saving && !gL1); gFound = 1; linkUp(true); settle(1); CHECK(gStation == want(to));}
    if (end == 2) {wuji_idle = (int32_t)from; tried = gTried; settle(1); CHECK(gTried == tried);}               // taken back: nothing to say any more
    ++cells;
  }
  printf("ok   %u cases of a link without a station: one try a second, no line\n", cells);
  gWhere = "the line"; start(true, true, 5u << 16 | 22); CHECK(gLine == "wifi: power save 2 on 1 stations, 0x5"); panel(false); settle(1000); CHECK(gLine == "wifi: power save 0 on 1 stations, 0");
  panel(true); settle(1000); wuji_idle = 0x10010016; settle(1000); CHECK(gLine == "wifi: power save 2 on 1 stations, 0x1001"); printf("ok   %s\n", gLine.c_str());
  gWhere = "dark, lit and dark within a second"; start(true, false, 22); for (int i = 0; i < 3; i++) {panel(true); round_(); CHECK(gStation == 2); ++gNow; panel(false); round_(); CHECK(gStation == 0); ++gNow;} puts("ok   the panel is followed at once, however often it turns");
  // the switch: the thread is woken when the panel turns, whatever kern.wuji_idle says
  gWhere = "the wake"; wuji_idle = 0; panel(false); unsigned wakes = gWakes; panel(true); idleSwitch(true); CHECK(gWakes == wakes + 1 && wuji_wifi_save == 10); panel(false); CHECK(gWakes == wakes + 2 && !wuji_wifi_save);
  printf(gBad ? "FAIL %u checks\n" : "ok   all\n", gBad); return gBad != 0;
}
