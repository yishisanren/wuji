// SPDX-License-Identifier: BSD-2-Clause-Patent
// The board between the system and the bridge, for awdl_bridge_host.c's case "asked": WifiAwdlCore.h's request handler over
// WifiAwdl.cpp's own opsTxAction(), which scripts/check-awdl-bridge-host.py cuts out of it (tx_action.inc). Errors are Darwin's, as there.
#include <cerrno>
#include <cstring>
#include "WifiAwdlCore.h"
#undef EINVAL
#undef EAGAIN
#undef EMSGSIZE
#undef ENETDOWN
#undef ENOBUFS
enum { EINVAL = 22, EAGAIN = 35, EMSGSIZE = 40, ENETDOWN = 50, ENOBUFS = 55 };
extern "C" int nw_wifi_awdl_tx_action(const uint8_t *dst_mac, uint32_t freq_mhz, const uint8_t *action_body, size_t len);
static sheng_awdl_ioctl_state state, *gAwdlState = &state;
#include "tx_action.inc"

static unsigned g_woken;
static void wake(void *) { g_woken++; }
extern "C" int board_asks(int type, unsigned *woken) {
  static sheng_awdl_ioctl_state st;
  static const uint8_t peer[6] = {2, 0xaa, 0xbb, 0xcc, 0xdd, 1}, record[] = {1, 9, 0}, frame[] = {0x7f, 0, 0x17, 0xf2, 8, 0x10, 3, 0};
  sheng_awdl_ops ops{}; ops.tx_action = opsTxAction; ops.wake_worker = wake;
  sheng_awdl_errnos err{}; err.err_inval = EINVAL; err.err_opnotsupp = 102;
  uint8_t b[64] = {}; int32_t val = 0; uint32_t len = 44;
  memcpy(b + 4, peer, 6);
  if (type == 120) { b[16] = 12; memcpy(b + 20, record, 3); len = 32; }      // a record for one peer
  else { b[20] = 149; memcpy(b + 24, frame, sizeof frame); }                 // a whole action frame, and its channel
  g_woken = 0;
  const int rc = sheng_awdl_handle_ioctl(&st, &ops, &err, 1, type, &val, &len, b, sizeof b);
  *woken = g_woken;
  return rc;
}
