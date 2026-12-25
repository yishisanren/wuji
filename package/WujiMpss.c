/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji cellular, experiments 1 to 5 and 7: does TrustZone let the modem (MPSS) run under our UEFI, Gunyah and XNU, which services does it
 * offer once it has its files, does it get along with an IPA that we set up, and does a packet get out and back? And =8, macOS on the
 * mobile network. The modem is started, watched, and stopped again. The radio only in =7 and =8; no voice, no messages, no PIN, nothing
 * written to the storage or the card.
 *
 * Boot-arg wuji-mpss (macOS: unless =0; iPadOS: only =1) registers the write-only, root-only sysctl kern.wuji_mpss; without it nothing here runs. From the computer:
 *   =1  the checks: firmware files, PAS support, SMEM, DSM segment 2 to the modem and back, the rmtfs buffer shared and back, and
 *       where the modem's four partitions are (UFS LUN 5, never written)
 *   =2  the modem started, its storage server (rmtfs) says "no", and stopped; once a boot, only after =1 has passed
 *   =3  the same with its four files served from copies in memory, read twice from those partitions before anything of it is powered, and its
 *       configuration over TFTP (QcomTftp.c), two read-only questions to its services, and its memory left to it until the restart
 *   =4  =3, and while the modem runs the IPA is set up (WujiIpa.c); that its clock is on is never said; stopped 12 s after the start
 *   =5  =4, the modem told that the clock is on, the two IPA drivers' handshake over QMI, and then watched until 30 s after the start
 *   =6  =5, until 150 s
 *   =7  =5, and once the handshake is through: the card, the network, an IPv4 session, five pings and one DNS question (WujiCellQmi.h,
 *       WujiCellPing.h), hung up, low power; 150 s at most. The modem's own profile is dialled, and should that be refused the APN in
 *       kern.wuji_cell_apn (root, write-only), or without one, the refusal being for the APN, the home network's
 *   =8  =5, and then the sessions of =7 for the interface of WujiCell.cpp, one after the other. Returns once the modem and the IPA are ready:
 *       whatever keeps a session away is waited for, and kern.wuji_cell (everybody, read-only) says what
 *   =0  ends =8 the way =7 ends, and returns when it is over
 * iPadOS has neither the partitions nor =3 to =8 (ENOTSUP).
 * =2 to =8 together once a boot, =4 to =8 not after kern.wuji_ipa. What =4 to =8 do to the IPA stays until the restart.
 * All but =8 run in the caller's thread and return its errno; =8 runs whole, from the files to the modem's stop, in a thread of its own.
 * Steps, parameters and the way back: docs/2026-12-22-cellular-exp1.md, 2026-12-23-cellular-exp2.md, -exp3.md, -exp5.md, -dial.md and
 * -live.md of the port's workspace.
 *
 * Sources: Android's wuji.dts (remoteproc-mss@04080000, qcom,smp2p-modem, /reserved-memory); Linux qcom_q6v5_pas.c for the order;
 * scm_smc*, qmp_send, carve_store and the PAS calls are WujiAudioPas.c's (static there), proven on this tablet with the ADSP.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/fcntl.h>
#include <sys/uio.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include "WujiLog.h"
#include "WujiSleep.h"
#include "WujiAudio.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "QcomQmp.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "QcomGlink.h"
#include "QcomQrtr.h"
#include "QcomTftp.h"
#include "WujiMpssCore.h"
#include "WujiIpa.h"
#include "WujiIpaQmi.h"
#include "WujiCellQmi.h"
#include "WujiCellPing.h"
#include "WujiCell.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);
extern boolean_t pmap_valid_address(uint64_t addr);
extern lck_mtx_t pg_scm_lock __attribute__((weak_import));  /* WujiGpu.c */
extern lck_mtx_t so_scm_lock __attribute__((weak_import));  /* WujiSoccpStart.c */
void wuji_mpss_init(void);
void wuji_cell_reset(void);
/* The interface: macOS only, WujiCell.cpp is not in the iPadOS kernel. None of our locks is held at any of these calls. */
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
extern bool wuji_cell_prepare(void) __attribute__((weak_import));
extern void wuji_cell_session(const struct wuji_cell_session *s) __attribute__((weak_import));
extern void wuji_cell_receive(const uint8_t *packet, size_t length) __attribute__((weak_import));
extern void wuji_cell_receive_flush(void) __attribute__((weak_import));
extern void wuji_cell_room(void) __attribute__((weak_import));
#define NET(call, ...) do { if (&call) call(__VA_ARGS__); } while (0)
#define NET_READY() (&wuji_cell_prepare && wuji_cell_prepare())
#define MP_HAS_FS 1
extern int wuji_ufs_modem_read(uint8_t *const dst[4], const size_t size[4]);       /* bsd/dev/wuji_ufs.c, patch 0108 */
#else
#define NET(call, ...) do { } while (0)
#define NET_READY() true
#define MP_HAS_FS 0
#endif

/* Constants outside __TEXT, as WujiAudioPas.c's WA_STR. */
#define MP_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
MP_STR(kFwRoot, "/private/var/ngpu/firmware");
MP_STR(kDir, "qcom/modem");
MP_STR(kPathFmt, "%s/%s/%s");
MP_STR(kMdtFmt, "%s.mdt");
MP_STR(kSegFmt, "%s.b%02u");
MP_STR(kMain, "modem");
MP_STR(kDtb, "modem_dtb");
MP_STR(kCx, "cx.lvl");
MP_STR(kMss, "mss.lvl");
MP_STR(kSh0, "SH0");
MP_STR(kSh1, "SH1");
MP_STR(kSn3, "SN3");
MP_STR(kIp0, "IP0");
MP_STR(kMc0, "MC0");
MP_STR(kQmpOn, "{class: image, res: load_state, name: modem, val: on}");
MP_STR(kQmpOff, "{class: image, res: load_state, name: modem, val: off}");
MP_STR(kMasterKernel, "master-kernel");
MP_STR(kSlaveKernel, "slave-kernel");
MP_STR(kIpa, "ipa");
MP_STR(kIpcrtr, "IPCRTR");
MP_STR(kBootArg, "wuji-mpss");
MP_STR(kFs1, "/boot/modem_fs1");
MP_STR(kFs2, "/boot/modem_fs2");
MP_STR(kFsg, "/boot/modem_fsg");
MP_STR(kFsc, "/boot/modem_fsc");
MP_STR(kTunning, "/boot/modem_tunning");
MP_STR(kOther, "(another name, not printed)");
MP_STR(kItsOwn, "(a file of its own, not printed)");
MP_STR(kOidName, "wuji_mpss");
MP_STR(kOidFmt, "I");
MP_STR(kEmpty, "");
MP_STR(kToModem, "to the modem");
MP_STR(kBack, "back to us");
MP_STR(kShared, "shared with the modem");
MP_STR(kNone, "told there is none");
MP_STR(kThere, "there");
MP_STR(kMissing, "MISSING");
MP_STR(kGiven, "opened");
MP_STR(kModemPd, "msm/modem/root_pd");
MP_STR(kGps, "gps/gps_service");
MP_STR(kRead, "read");
MP_STR(kWrite, "write");
MP_STR(kBadPath, "(a path refused, not printed)");
MP_STR(kReadWrite, "/readwrite/");
MP_STR(kApnOidName, "wuji_cell_apn");
MP_STR(kApnOidFmt, "A");
MP_STR(kWantOidName, "wuji_cell_want");
MP_STR(kDataOidName, "wuji_cell_data");
MP_STR(kStateOidName, "wuji_cell");
MP_STR(kStateFmt, "stage=%s why=%s radio=%u audio=%d slot1=%s slot2=%s use=%u net=%s");
MP_STR(kParkFmt, " park=%s round=%u seconds=%d err=%u unmet=%s quiet_ms=%u held_ms=%u came=%u first_ms=%u answer_ms=%u reg_ms=%u session_ms=%u trip_ms=%u "
	"step=%u");
MP_STR(kNoCard, "none");
MP_STR(kCard, "card");
MP_STR(kEsim, "esim");
MP_STR(kInit, "the IPA's handshake");
MP_STR(kGivenApn, "the given");
MP_STR(kHomeApn, "the home network's");
MP_STR(kNotAsked, "not asked");
MP_STR(kNotData, ": NOT DATA");
MP_STR(kNetworkEnd, "the network has ended it");
MP_STR(kModemEnd, "the modem has ended it by itself");
MP_STR(kEnded, "it has ended, by whom is not told");
MP_STR(kServiceGone, "a service has gone");
MP_STR(kOtherCard, "the card is not the wanted one any more, or not ready");
MP_STR(kNo4G, "no network with 4G alone");
MP_STR(kNoWay, "nothing comes back since the modem was parked");
MP_STR(kRoaming, "roaming");
MP_STR(kAnswered, "answered");
MP_STR(kTftpOk, "ok");
MP_STR(kTftpNotFound, "not found");
MP_STR(kTftpRefused, "refused");
MP_STR(kTftpNoRoom, "no room");
MP_STR(kTftpEnded, "ended by the modem");
MP_STR(kTftpCut, "cut off");
MP_STR(kTftpNoAnswer, "no answer");
MP_STR(kTftpFailed, "failed");
static const char *const kTftpResults[] __attribute__((section("__DATA_CONST,__const"))) = {[QcomTftpOk] = kTftpOk,
	[QcomTftpNotFound] = kTftpNotFound, [QcomTftpRefused] = kTftpRefused, [QcomTftpNoRoom] = kTftpNoRoom, [QcomTftpEnded] = kTftpEnded,
	[QcomTftpCut] = kTftpCut, [QcomTftpNoAnswer] = kTftpNoAnswer, [QcomTftpFailed] = kTftpFailed};
_Static_assert(sizeof(kTftpResults) / sizeof(kTftpResults[0]) == QcomTftpResults, "a word for each result");
/* The names of rmtfs worth printing; the first MP_FILES are served by =3 (fs_read), and printed without "/boot/modem_". */
#define MP_FILES         4u
#define MP_FS_PREFIX     12u
static const char *const kPaths[] __attribute__((section("__DATA_CONST,__const"))) = {kFs1, kFs2, kFsg, kFsc, kTunning};

#define MP_PAS_MAIN      4u              /* Linux sm8750_mpss_resource, Kaanapali the same */
#define MP_PAS_DTB       0x26u
#define MP_SMEM_PA       0x81d00000ull   /* as WujiSoccp.cpp, WujiAudio.cpp */
#define MP_SMEM_SIZE     0x200000u
#define MP_MUTEX_PA      0x1f43000ull    /* TCSR mutex 3 (DT hwlock 3 of syscon@1f40000) */
#define MP_IPCC_PA       0x1106000ull
#define MP_QMP_PA        0xc300000ull
#define MP_IPCC_CLIENT   2u              /* DT mboxes <&ipcc 2 0>, <&ipcc 2 2> */
#define MP_PID           1u
#define MP_ITEM_OUT      428u            /* DT qcom,smem <435 428> */
#define MP_ITEM_IN       435u
#define MP_ITEM_CRASH    421u
#define MP_ITEM_DESC     478u            /* GLINK, as every edge */
#define MP_ITEM_TX       479u
#define MP_ITEM_RX       480u
#define MP_GLINK_FIFO    0x4000u
#define MP_INTENT_SIZE   0x4400u         /* the largest of DT's IPCRTR intents, for all of them */
#define MP_INTENTS       10u
#define MP_CX_LEVEL      0x180u          /* DT cx-uV-uA */
#define MP_MSS_LEVEL     0x140u          /* DT mx-uV-uA (mss.lvl) */
/* slave-kernel bits, DT interrupts-extended of remoteproc-mss */
#define MP_FATAL         (1u << 0)
#define MP_READY         (1u << 1)
#define MP_HANDOVER      (1u << 2)
#define MP_STOP_ACK      (1u << 3)
#define MP_BUS_TRIES     3u
/* VMIDs: HLOS, MSS_MSA, NAV. Our DT's rmtfs node has no qcom,vm-nav-path: NAV is never given the buffer, only taken as an owner that an
 * earlier boot may have left (IH mpss.c rmtfs_share, 2026-11-14). */
#define MP_HLOS          3u
#define MP_MSA           15u
#define MP_NAV           0x2bu
/*
 * TrustZone takes no modem header above 4 GB (ios-hyper, same SoC), and XNU owns only 0x8c0000000 up: a corner of UEFI's DBI_Dump
 * range (0xaa980000 + 0x5770000, NoHob), 1 MB behind WujiAudio.cpp's buffer, whose reasoning at kBufferPa holds here too.
 */
#define MP_LOW_PA        0xaf100000ull
#define MP_LOW_SIZE      0x10000u
#define MP_LOW_MAIN      0x0000u         /* the modem's header and hash */
#define MP_LOW_DTB       0x4000u
#define MP_LOW_ARGS      0x8000u         /* the memory assignment's lists */
#define MP_LOW_SLOT      0x4000u
#define MP_LOW_IPA       0xc000u         /* the header of the IPA's firmware */
/* In MP_LOW_ARGS: the owners now, the memory, the owners to be, the arguments past the third register. */
#define MP_MAX_VMS       3u
#define MP_ARG_MEM       64u             /* {address, size} */
#define MP_ARG_TO        128u            /* {vmid, permission, context, context size, 0} each */
#define MP_ARG_MORE      208u            /* four 64-bit words */
#define MP_ARG_END       240u
_Static_assert(4 * MP_MAX_VMS <= MP_ARG_MEM && MP_ARG_MEM + 16 <= MP_ARG_TO && MP_ARG_TO + 24 * MP_MAX_VMS <= MP_ARG_MORE &&
    MP_ARG_MORE + 32 <= MP_ARG_END && MP_LOW_ARGS + MP_ARG_END <= MP_LOW_SIZE, "the assignment's lists overlap");

/* From auth_and_reset: watched up to 8 s, the stop acknowledged by 12 s, TrustZone's shutdown retried up to 15 s; =3 12, 14 and
 * 16 s: without our SMP2P "ipa" entry the modem's IPA driver waits, and asserts at about 19 s (ios-hyper, same SoC). =4 and up from the
 * moment they stop it, 5 s as Linux's qcom_q6v5_request_stop and 2 s: 2 s were too few after a session (2026-12-23). */
#define MP_RUN_MS        (mp_run_ms ? mp_run_ms : mp_serving ? 12000u : 8000u)
#define MP_LAST_MS       (mp_began ? mp_began : MP_RUN_MS)
#define MP_STOP_MS       (mp_down_by ? MIN(MP_LAST_MS + 5000u, mp_down_by - MP_AFTER_MS - 2000u) : \
	mp_serving ? MP_LAST_MS + (mp_run_ms ? 5000u : 2000u) : 12000u)
#define MP_OFF_MS        (mp_down_by ? mp_down_by - MP_AFTER_MS : mp_serving ? MP_STOP_MS + 2000u : 15000u)
#define MP_SCM_MS        10000u          /* one SCM call with its waits; on the way back from a start no longer than MP_OFF_MS leaves */
#define MP_AFTER_OPEN_MS 1000u           /* once rmtfs has been asked and answered */
/* =4 and up; all but the last four from the modem's start */
#define MP_IPA_MS        10000u          /* the IPA is all set up by then, or this ends */
#define MP_LINE_MS       150u            /* a "next:" line of the IPA's gets so long to the disk when the log's writer does not say */
#define MP_IPA_SCM_MS    1000u           /* a call for the IPA's firmware: the modem waits meanwhile */
#define MP_LOOK_MS       100u
#define MP_ALIVE_MS      2000u
#define MP_SERVICE_MS    15000u          /* from the IPA set up, our answer, or when the modem's IPA service went: it is there */
#define MP_INIT_MS       10000u          /* from INIT_DRIVER to its answer; from the modem's "driver up" to its microcontroller's */
#define MP_CHANNELS_MS   1000u           /* the modem's GSI channels stopped, once it is off */
/* =7: together 150 s, with 8 s for cell_down() and 8 s for the modem's stop; the requests' own times are in WujiCellQmi.h */
#define MP_CELL_MS       134000u
#define MP_CELL_DOWN_MS  3000u           /* the session stopped; low power */
#define MP_CELL_OFF_MS   2000u           /* low power is answered at once, the modem still leaves the network */
#define MP_CELL_CARD_MS  20000u          /* from the handshake: the card is ready */
#define MP_CELL_NETWORK_MS 60000u        /* from online: registered and attached */
#define MP_CELL_REGISTER_MS 10000u       /* from online: it is told once to register */
#define MP_CELL_LOOK_MS  1000u           /* between two looks at the card or the network */
#define MP_CELL_LOW_MS   2000u           /* from low power to online */
#define MP_CELL_AGAIN_MS 6000u           /* the packet domain was not there yet: dialled again */
#define MP_CELL_PING_MS  1000u
#define MP_CELL_LATE_MS  3000u           /* after the last ping */
/* =8, once the modem and the IPA are ready */
/* shortcut: ms_since() counts 49 days in 32 bits, the modem is stopped before that; 64-bit times once a tablet stays up so long */
#define MP_NO_LIMIT      (UINT32_MAX - 60000u)
#define MP_CELL_SEEK_MS  10000u          /* between two looks at the network without a session, so often, and with one for */
#define MP_CELL_SEEKS    90u
#define MP_CELL_WATCH_MS 900000u         /* so long from online: every look is told of, too */
#define MP_CELL_LONG_MS  60000u          /* a session that lasted so long: the pauses begin anew; and between two looks with a session, at a lock */
#define MP_CELL_CALM_MS  5000u           /* between two looks at the card, after MP_CELL_CARD_MS or a session */
#define MP_CELL_DIAL_S   90u             /* the network is asked up to five times, 16 s each (3GPP 24.501, T3580): the modem gives up first */
#define MP_CELL_4G_MS    20000u          /* with 4G alone: from when it was asked for; a network that lets us dial is there by then */
#define MP_CELL_OWN_MS   25000u          /* the other way, on 5G: no dial sooner after online; 0: at once. Many of those before 2.3 s had no answer */
#define MP_CELL_TOLD_MS  200u            /* with 4G alone, before a dial: what is allowed is told by then, some 1 ms behind the network */
#define MP_CELL_LAST_MS  (MP_CELL_LONG_MS - 1000u)       /* a look then, too: behind the minute it is 4G alone again. Its three answers take some 0.1 s */
#define MP_CELL_PINGS_MS 15000u          /* the pings are given up */
#define MP_CELL_SUM_MS   600000u         /* a line with the counts */
#define MP_PARK_LET      9               /* kern.wuji_mpss: not parked any longer */
#define MP_PARK_SLEEP    (-1)            /* for the whole tablet's sleep: nobody listens, until it is let go */
#define MP_PARK_WAKE     (-2)            /* and that: only the sleep lets go of its own round, and of no other. kern.wuji_mpss does not take it */
#define MP_PARK_MS       6000u           /* parked: to be taken up by the thread, and from there to be quiet */
#define MP_PARK_WAIT_MS  15000u          /* whoever has asked waits no longer, whatever keeps the thread */
#define MP_PARK_LOW_MS   2000u           /* from low power, */
#define MP_PARK_STILL_MS 1500u           /* and so long without a word from the modem */
#define MP_PARK_BACK_MS  60000u          /* what has come back until then is told */
#define MP_BUSY_MS       100u            /* after a packet: a look every 1 ms */
#define MP_CALM_MS       5000u           /* then every 10 ms, and after this every 50 */
#define MP_RESET_MS      10000u          /* a restart waits so long for the modem's stop */
/* From the word to stop to the last vote taken back, one limit for all of it, the lines' own 50 ms too: to hang up, for low power and to leave the
 * network it has the first MP_LEAVE_MS (1 s at most for each answer); 5 s for the answer to the stop, or what is left before 2 s for the shutdown
 * and MP_AFTER_MS. Measured on the tablet, 2026-12-23: 2.1 s, 0.5 s, 1.8 s, then 0.1 s for the channels. */
#define MP_DOWN_MS       9700u
#define MP_LEAVE_MS      3500u
#define MP_DOWN_LEAST_MS 4000u           /* but so long from where it is noticed: 1.4 s for the answer to the stop, then as below */
#define MP_AFTER_MS      600u            /* once the modem is off, had it taken all it may: MP_CHANNELS_LEAST_MS, the AOSS told, the votes */
#define MP_CHANNELS_LEAST_MS 300u
#define MP_VOTES_MS      1250u           /* the AOSS told, when the modem was faster, */
#define MP_RAILS_MS      150u            /* and the votes */
#define MP_QMP_MS        3000u           /* the AOSS told, without a limit for all of it: its mailbox free, its channel up, its answer */
_Static_assert(MP_LEAVE_MS + 2000u + 2000u + MP_AFTER_MS <= MP_DOWN_MS && MP_DOWN_MS + 300u <= MP_RESET_MS, "the hardware has its time before a restart");
_Static_assert(MP_CHANNELS_LEAST_MS + 150u + MP_RAILS_MS <= MP_AFTER_MS && 1100u + MP_RAILS_MS <= MP_VOTES_MS, "and so have the channels and the AOSS");
_Static_assert(MP_CELL_MS + 2 * MP_CELL_DOWN_MS + MP_CELL_OFF_MS + 7000 + MP_CHANNELS_MS <= 150000, "=7 is over in 150 s");
/* =3 */
#define MP_HANDLES       10u             /* as the rmtfs daemon */
#define MP_SECTOR        512u
#define MP_QUIET_MS      1500u           /* not a word from the modem for so long, and both questions answered: that was all */
#define MP_SEND_MS       1000u           /* a packet the modem's side does not take is tried again for so long */
#define MP_SERVER_LINES  64u
#define MP_TFTP_LINES    60u
#define MP_RMTFS_LINES   16u
#define MP_QMI_PORT      4u              /* our two questions come from here; 1 to 3 are our services' */
#define MP_IPA_PORT      5u              /* =5 and up: our IPA service, and from where we ask the modem's */
#define MP_IPA_ASK_PORT  6u
#define MP_CELL_PORT     7u              /* =7: its six services are asked from here */
#define MP_EXTRA_PORT    8u              /* =8: and NAS is asked its four other questions from here */
#define MP_FIRST_ASK_MS  2000u           /* =4 and up: a service is asked so long after it came, and then again and again */
#define MP_ASK_AGAIN_MS  5000u
_Static_assert(16 + QCOM_QRTR_HEADER + 4 + QCOM_TFTP_MAX_BLOCK <= MP_GLINK_FIFO / 2, "GLINK takes no message over half its FIFO");
/* What the services are asked, once each. A QRTR node and port are the QMI client: there is no client ID to get first. */
enum { MP_DMS, MP_UIM, MP_QUESTIONS };
static const struct {uint8_t service, message;} kQuestions[MP_QUESTIONS] __attribute__((section("__DATA_CONST,__const"))) = {
	{2, 0x2d},                      /* DMS Get Operating Mode */
	{11, 0x2f},                     /* UIM Get Card Status */
};

/* =4 and up: the log to the disk now, not within 2 s. Not while =8 only runs. */
#define LAND() do { if (mp_run_ms && !mp_quiet) (void)wuji_log_ask(); } while (0)
#define TELL(format, ...) do { WUJI_LOG("mpss: " format "\n", ##__VA_ARGS__); LAND(); } while (0)
#define NEXT(format, ...) do { TELL("next: " format, ##__VA_ARGS__); IOSleep(50); } while (0)
#define STEP(format, ...) do { if (!mp_quiet) TELL(format, ##__VA_ARGS__); } while (0)       /* not in =8 once it has had a session */

enum { StFiles, StMemory, StPas, StSmem, StBus, StRails, StLoadState, StDsm1, StDsm2, StRmtfs, StSmp2p, StDtb, StLoad, StStart, StWatch, StFs };
static const uint8_t kChecks[] = {StFiles, StMemory, StPas, StSmem,
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	StFs,
#endif
	StDsm2, StRmtfs};
static const uint8_t kStart[] = {StFiles, StMemory, StPas, StSmem,
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	StFs,
#endif
	StBus, StRails, StLoadState, StDsm1, StDsm2, StRmtfs, StSmp2p,
	StDtb, StLoad, StStart, StWatch};

/* One packet waiting for the modem's intent or FIFO room; big holds one that data does not. */
#define MP_QUEUE 64u
struct mp_packet {uint32_t length; uint8_t *big; uint8_t data[512];};
#define MP_TFTP_QUEUE 8u                 /* TFTP sends more once so few wait */
_Static_assert(MP_TFTP_QUEUE + QCOM_TFTP_TICK_PACKETS <= MP_QUEUE - 16, "room for the other answers");

struct mp_run {
	int value;                      /* 1 to 8 */
	uint32_t held;                  /* 1 << step: something of that step has to be taken back */
	unsigned bus_tries;             /* at the handover; once more at the end */
	bool auth_ok, ready, asked, sent;
	bool may_run, dtb_may_run;      /* TrustZone did not say no to the start: it said yes, or never finished answering */
	bool fs_lost;                   /* a read of its partitions never came back: the votes for it stay, and no modem on this boot */
	bool stuck;                     /* it or its DTB image could not be shut down: nothing is taken from under it any more */
	uint32_t slave;                 /* the modem's slave-kernel, last seen; without MP_READY once it is `gone` */
	bool guard, gone;               /* park_gone(): stopped out of a round; not the modem any more that the round began with */
	uint64_t started, asked_at;     /* mach time */
	struct mpss_image main, dtb;
	uint8_t *main_mdt, *dtb_mdt;
	size_t main_bytes, dtb_bytes;
	QcomSmp2p p2p;
	int stop_entry;
	QcomGlink glink;
	QcomGlinkChannel *channel;
	uint8_t *intents;
	bool linked;
	QcomQrtr qrtr;
	struct mp_packet queue[MP_QUEUE];
	uint32_t q_head, q_count, q_lost;
	unsigned opens, others;
	/* =3 */
	struct {
		uint8_t *data;
		size_t size;
		bool opened;
		uint32_t reads, writes;
		uint64_t bytes;         /* read */
	} file[MP_FILES];
	struct {
		bool used;
		uint8_t file;
		uint32_t node;
	} handle[MP_HANDLES];
	vm_offset_t shared;             /* the rmtfs buffer */
	uint64_t moved_at, queued_at;   /* mach time: the modem's last packet; the queue's first packet became the first */
	unsigned servers, lookups, locator, refused;
	QcomTftp tftp;
	uint32_t tftp_seen[MP_TFTP_LINES];
	unsigned tftp_lines, tftp_requests, tftp_again, tftp_hidden;
	struct {
		bool asked, answered;
		uint32_t node, port;
		/* =4 and up: asked at `due`, in ms from the start (0: no service); what was told of its last answer */
		uint32_t due, told;
	} question[MP_QUESTIONS];
	uint16_t question_from;         /* the transactions before the first question's: others once it has been parked */
	/* =4 and up; times in ms from the start */
	bool acknowledged;              /* the stop */
	struct {
		int entry;                      /* our SMP2P entry "ipa" */
		uint32_t theirs;                /* the modem's, last seen */
		bool entered, asked, ready, loose, answered, sent, accepted, registered, complete, up, late;
		uint32_t stepped, looked, alive, waits_from, sent_at, up_at;
		uint32_t item, item_size;       /* SMEM item 497, once it is there */
		uint16_t number;                /* INIT_DRIVER's transaction: another one each time */
		uint32_t node, port;            /* the modem's IPA service; port 0: none */
		uint32_t to_node, to_port;      /* who registered for our indication */
		uint32_t loaded;                /* the microcontroller's word, last seen */
		unsigned requests, unknown, rules;
	} ipa;
	/* =7; times in ms from the start but for sent_at */
	struct {
		unsigned step, asking;          /* of WujiCellQmi.h */
		int err;                        /* why it is over */
		bool began, waiting, open, done, leaving;
		bool switched, provisioned, lowered, again;     /* each once a run */
		bool with_apn;                  /* the modem's own profile was refused */
		int switch_error, provision_error;      /* the modem's answers to the first two */
		uint8_t want;                   /* CellWantAny, ... */
		uint8_t card_at;                /* the physical slot of the card that is used, from 1; 0: CellWantAny has not chosen yet */
		/* What was said of the card is of one generation: each word of the card's service, each of the six services that goes and the router's
		 * new start begin another (cell_changed()). step_gen: the step's, and that of the request it has sent. mapped: the last in which 0x47
		 * has said that the card that is used is at logical slot 1 (=7 takes it for granted at first). checked: the last in which it was ready
		 * behind that, and nothing but a look at the network was asked since. Both count in their own generation only; 0: none. */
		uint32_t gen, step_gen, mapped, checked;
		uint8_t logical[2];             /* where the two physical slots were last seen */
		uint8_t there;                  /* a bit for each physical slot with a card */
		bool touched;                   /* online was asked for: low power at the end */
		uint16_t number;
		uint32_t since, due, asked_at, card_from, online_at, handle;
		uint32_t told, card_told, slots_told;   /* what was last told of the network, the card and the slots */
		struct {uint32_t node, port, instance;} at[CellServices];       /* port 0: not there */
		struct cell_card card;
		struct cell_settings net;
		uint32_t to, sent, back;        /* who is pinged; a bit for each of cell_reply() */
		uint64_t sent_at[CELL_NAME + 1];        /* mach time */
		unsigned pings, others;
		char apn[CELL_APN_MAX + 1];     /* =7: from its beginning; =8: with_apn's */
		uint32_t apn_seen;              /* mp_apn_set, when it was chosen */
		/* =8 */
		bool stays;                     /* the modem and the IPA are ready: what ends a session, or keeps one from coming, is no end any more */
		bool settled;                   /* and it has had a session */
		bool held;                      /* slot 2 was refused: nothing more is asked */
		bool no_apn;                    /* refused for its APN, and no other is known: nothing is asked until one is written */
		bool apn_worked;                /* with_apn has made a session */
		uint8_t why;                    /* WhyNone, ...: there is no session */
		uint32_t missing;               /* not registered since */
		/* The last dial, by the service and the number it went out with. out: neither refused nor a session with a handle to hang up by. Until
		 * it is one of them, or the service is at another port, or the router new, there may be a session that nobody can end, and there is no
		 * other dial. A service that goes and is back at that port may have got the dial: it is waited for. number: 0 once nobody answers it
		 * any more. handle: of an answer while no service is there; the next one's if it is at that port and nobody has ended it by then. at: when
		 * it went out, until this try is over. */
		struct {uint32_t node, port, handle, at; uint16_t number; bool out;} dial;
		bool said;                      /* the step's "next:" is on the disk */
		uint32_t unsent;                /* ms from the start: since then GLINK has not taken the request; 0: there is none like that */
		bool pinged;                    /* the pings are over */
		const char *lost;               /* why the session, or the way to it, has to begin anew: at the next cell_turn() */
		unsigned resume;                /* of the steps from CellPort to CellStart the first that is not done; only their own answers go on with it */
		unsigned tries, looks, redials;         /* since when the pauses grow: refused dials and other failures; looks that find no network */
		int refusal;                    /* the last QMI error, */
		struct cell_end end;            /* and why a dial or a session has ended */
		uint32_t pause, up_at, summed;  /* up_at 0: no session, and the interface knows */
		uint32_t look, look_gen;        /* with a session: the next look at the card, and the generation of the last one */
		bool look_net;                  /* and behind it one at the network */
		uint8_t radio, place;           /* CellNowhere, ... */
		uint16_t country;               /* the network's at the last look that let us dial, or stay */
		bool data_first;                /* kern.wuji_cell_data */
		uint8_t used, used_before;      /* CellUse: UseNot, ...; and who came first before it */
		/* The four other questions to NAS. They take no part in the steps: nothing waits for them. extra_asked: the number of each that has no
		 * answer yet, 0: none. look_open: the serving system of this look is told, and the look has had no line yet. */
		struct cell_extra extra;
		uint16_t extra_asked[CellExtras], extra_number;
		bool look_open;
		uint64_t look_told;             /* what the last line of a look said, but for the signal */
		uint16_t own;                   /* the radios that were allowed before Cell4G; 0: not told, and nothing is changed */
		bool only, giving, widened;     /* CellOwn is owed; cell.said is about it; it is done, and 5G was not seen since */
		uint8_t way;                    /* WayOpen, ...: how this try dials, once that is settled (cell_way()) */
		bool flip;                      /* this try, or the next one, goes the card's second way: own, but with the eSIM 4G alone (cell_way()) */
		uint32_t own_due, net_from;     /* CellOwn not before; since when this try waits for a network that lets us dial, 0: it does not */
		uint32_t received;
		uint32_t moved, moved_at, sent_seen;    /* cell_pace() */
	} cell;
};

static vm_offset_t mp_smem, mp_mutex, mp_ipcc, mp_qmp, mp_low;   /* ml_io_map windows: mapped once, for good */
static QcomSmem mp_sm;
static QcomSmemPartition mp_part;
static QcomQmp mp_q;
static bool mp_qmp_open;
static uint64_t mp_stopping;             /* mach time of the modem's start, once it is being stopped; else 0 */
static bool mp_serving;                  /* =3 and up is running: its limits */
static uint32_t mp_run_ms;               /* =4 and up: how long the modem is watched; else 0 */
static uint32_t mp_began;                /* =4 and up: ms from the modem's start, once it is being stopped */
static uint32_t mp_down_by;              /* =8: ms from there, or from the boot without a modem, when all has to be over (MP_DOWN_MS); else 0 */
static bool mp_loading;                  /* the IPA's firmware is being loaded with a modem running */
static struct mpss_gate mp_gate;
static bool mp_stuck;                    /* mp_run.stuck, of whichever run: the tablet had better not sleep */
LCK_GRP_DECLARE(mp_grp, "wuji_mpss");
static bool mp_quiet;                    /* =8 only runs: few lines, none of them asked to the disk */
/* =8, =0 and wuji_cell_reset(). Once a boot, so each only ever becomes true. */
static bool mp_live;                     /* =8 has been let in */
static uint64_t mp_restart;              /* mach time: a restart is on its way since; the modem is not started any more */
static bool mp_stop, mp_up, mp_over;     /* atomic: it is to end; the modem and the IPA are ready, until it is stopped; its thread is done */
static uint64_t mp_told;                 /* mach time of mp_stop, before it */
static int mp_result, mp_undo;           /* what it ended with, before mp_over */
/* wuji_cell_transmit(), any thread, atomic: calls that found a session; of them those that found the ring full; bytes, and those that came */
static uint32_t mp_sent, mp_full;
static uint64_t mp_sent_bytes, mp_received_bytes;
static bool mp_dozing;                   /* the thread sleeps longer than 1 ms; also what it waits on */
LCK_MTX_DECLARE(mp_lock, &mp_grp);       /* mp_gate, mp_stuck, mp_apn, mp_want, mp_data, mp_live, mp_told and mp_restart */
static char mp_apn[CELL_APN_MAX + 1];
static uint32_t mp_apn_set;              /* atomic: so often it was written */
static uint8_t mp_want = CellWantAny;
static bool mp_data = true;
LCK_MTX_DECLARE(mp_scm_lock, &mp_grp);
/* kern.wuji_cell, atomic, all of it at once: the stage, why << 4, radio << 8, the slots with a card << 12, the one that is used << 14,
 * where it is registered << 16. In the order of kStages, kWhys and kPlaces. */
enum { StageOff, StageStarting, StageWaiting, StageOnline, StageStopping, StageFailed };
enum { UseNot, UseAsked, UseOver, UseTold };
enum { WayOpen, WayOwn, Way4G, Way4GAgain };       /* Way4GAgain: asked for a second time, as the first one did not hold */
enum { WhyNone, WhyNoCard, WhySlot, WhyLocked, WhyNoSignal, WhyDenied, WhyRoaming, WhyNoDial, WhyApn };
static const char kStages[][9] __attribute__((section("__DATA_CONST,__const"))) = {"off", "starting", "waiting", "online", "stopping", "failed"};
static const char kWhys[][9] __attribute__((section("__DATA_CONST,__const"))) = {"none", "nocard", "slot", "locked", "nosignal", "denied", "roaming",
	"nodial", "apn"};
/* The modem parked: the session hung up, low power, nothing under way; and later back to a session, on the same start. kern.wuji_mpss=N: for N
 * s, its wants still answered; -N: nobody listens; 9: enough; and the whole tablet's sleep (MP_PARK_SLEEP). All that others see is atomic.
 * `state`: the round << 16, why it has failed << 8, what kept it from being quiet last << 4, where it is. Whoever asks makes it ParkAsked under
 * mp_lock and may take that back; from ParkTaken on it is the thread's alone. seen: what there is to say of this round and of the one before, by
 * the round's lowest bit; the times in ms, 0: it has not come to that. */
enum { ParkNone, ParkAsked, ParkTaken, ParkQuiet, ParkBack, ParkOver };
enum { ParkMet, ParkDial, ParkBusy, ParkHangUp, ParkLow, ParkLink, ParkFifo, ParkOwed, ParkFiles, ParkIpa, ParkWord };
enum { ParkSeconds, ParkQuietMs, ParkHeld, ParkCame, ParkFirst, ParkAnswer, ParkReg, ParkSession, ParkTrip, ParkStep, ParkSeen };
static const char kParks[][6] __attribute__((section("__DATA_CONST,__const"))) = {"none", "asked", "taken", "quiet", "back", "over"};
static const char kUnmet[][9] __attribute__((section("__DATA_CONST,__const"))) = {"none", "dial", "busy", "hangup", "lowpower", "link", "fifo", "owed",
	"files", "ipa", "word"};
static struct {
	uint32_t state, let;                    /* let: the round that is to end, UINT32_MAX: none */
	uint32_t seen[2][ParkSeen];
	bool tied;                              /* a dial is not answered, or what the last round has left not taken: no sleep */
	struct mp_run *run;                     /* MP_PARK_SLEEP: the thread has stopped in park_held(), and leaves it only once `let`, under mp_lock */
	uint32_t from, low_at, still, let_at;   /* from here on the thread's own; ms from the modem's start; still: once quiet, since when it is */
	uint32_t word, asked;
	bool redone;
} mp_park;

/* From just what was read, so never another round. */
static bool
park_to(uint32_t was, uint32_t err, uint32_t unmet, uint32_t to)
{
	return __atomic_compare_exchange_n(&mp_park.state, &was, (was & ~0xffffu) | err << 8 | unmet << 4 | to, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

/* From the word for it until it is over. */
static bool
park_on(void)
{
	const uint32_t at = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE) & 15;
	return at >= ParkAsked && at <= ParkBack;
}

/* Of the round that is under way. */
static uint32_t *
park_seen(void)
{
	return mp_park.seen[__atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE) >> 16 & 1];
}

static void
park_note(unsigned what, uint32_t value)
{
	__atomic_store_n(&park_seen()[what], value, __ATOMIC_RELEASE);
}

static const char kPlaces[][9] __attribute__((section("__DATA_CONST,__const"))) = {"none", "home", "domestic", "abroad", "roaming"};
static uint32_t mp_state;

static void
settle(void)
{
#ifndef WUJI_MPSS_HOST_TEST
	__asm__ volatile ("dsb sy" ::: "memory");
#endif
}

static void
wr32(vm_offset_t b, uint32_t o, uint32_t v)
{
	settle();
	*(volatile uint32_t *)(b + o) = v;
	settle();
}

static uint32_t
ms_since(uint64_t t)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
	return (uint32_t)(ns / 1000000);
}

/* Why the modem is gone, or NULL; and its slave-kernel entry. Only read. */
static const char *
park_lost(const struct mp_run *m, uint32_t *slave)
{
	const bool whole = !qcom_smp2p_check_in(m->p2p.in, 0, MP_PID);
	const int kernel = whole ? qcom_smp2p_find_in(&m->p2p, kSlaveKernel) : -1;
	*slave = kernel < 0 ? 0 : qcom_smp2p_in_value(&m->p2p, kernel);
	return !whole ? "its item is none" : m->p2p.ssr_ack_enabled && (m->p2p.in[4] & QCOM_SMP2P_FLAG_RESTART_DONE) != m->p2p.ssr_acked ?
	    "begun anew" : *slave & MP_FATAL ? "failed" : *slave & MP_READY ? NULL : "not ready";
}

/* From the word for a round until the modem is off, before each look at what it has written: only read, nothing acknowledged. What is wrong once
 * stays so: nobody is asked any more, and nothing of its taken; what is left are the stop bit, its answer and the shutdown. */
static bool
park_gone(struct mp_run *m)
{
	uint32_t slave;
	if (!m->guard && !park_on()) {
		return false;
	}
	const char *const why = park_lost(m, &slave);
	if (why && !m->gone) {
		m->gone = m->guard = true;
		WUJI_LOG("mpss: park: THE MODEM IS GONE: %s, slave-kernel %#x, after %u ms\n", why, slave, ms_since(m->started));
	}
	m->slave = m->gone ? slave & ~MP_READY : slave;
	return m->gone;
}

/* On the way back, all that the modem had left taken: what it says now it was asked for since. */
static bool
park_returns(const struct mp_run *m)
{
	return (__atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE) & 15) == ParkBack && !m->cell.leaving;
}

/* How long after the modem was let go again it has come to this, the first time. */
static void
park_mark(const struct mp_run *m, unsigned what)
{
	if (park_returns(m) && !park_seen()[what]) {
		park_note(what, MAX(ms_since(m->started) - mp_park.let_at, 1u));
	}
}

static bool
mp_window(vm_offset_t *va, uint64_t pa, vm_size_t size)
{
	if (!*va) {
		*va = ml_io_map((vm_offset_t)pa, size);
	}
	return *va != 0;
}

/* ---- SCM (WujiAudioPas.c scm_smc_raw, scm_smc) ---- */

struct scm_res {
	uint64_t a0, a1, a2, a3;
};
#ifdef WUJI_MPSS_HOST_TEST
void scm_smc_raw(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct scm_res *res);
#else
static void
scm_smc_raw(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct scm_res *res)
{
	uint64_t a0 = fn, a6 = 0;
	for (int tries = 0; tries < 100000; tries++) {
		register uint64_t r0 __asm__("x0") = a0;
		register uint64_t r1 __asm__("x1") = arginfo;
		register uint64_t r2 __asm__("x2") = x2;
		register uint64_t r3 __asm__("x3") = x3;
		register uint64_t r4 __asm__("x4") = x4;
		register uint64_t r5 __asm__("x5") = x5;
		register uint64_t r6 __asm__("x6") = a6;
		register uint64_t r7 __asm__("x7") = 0;
		__asm__ volatile ("smc #0"
		    : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7)
		    :
		    : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		res->a0 = r0;
		res->a1 = r1;
		res->a2 = r2;
		res->a3 = r3;
		if (r0 != QCOM_SCM_INTERRUPTED) {
			return;
		}
		a0 = 1;
		a6 = r6;
	}
}
#endif

#define SCM_FN(svc, cmd)  ((uint64_t)qcom_scm_fn(svc, cmd))
#define SCM_WAITQ_SLEEP   2u
#define SCM_SVC_WAITQ     0x24u
#define SCM_WAITQ_RESUME  0x02u
#define SCM_WAITQ_GET_CTX 0x03u
#define SCM_WAKE_ONE      1u
#define SCM_SVC_MP        0x0cu
#define SCM_MP_ASSIGN     0x16u
#define SCM_ASSIGN_ARGS   0x1117u        /* seven arguments; 0, 2 and 4 are read-only buffers */

static uint32_t
scm_limit(void)
{
	const uint32_t gone = mp_stopping ? ms_since(mp_stopping) : 0;
	if (mp_loading) {
		return MP_IPA_SCM_MS;
	}
	return gone >= MP_OFF_MS ? 0 : MIN(MP_SCM_MS, MP_OFF_MS - gone);
}

/*
 * One SCM call at a time in the whole kernel: the lock order of WujiAudioPas.c. TrustZone's "busy" is asked again without the lock, as
 * Linux does. A call it has put to sleep (WAITQ) keeps the lock, as there: another caller's call in between left every later one asleep.
 * All of it ends after scm_limit(); the call itself and one look at the wait queue are always made. A call still asleep then is given
 * up: a0 stays SCM_WAITQ_SLEEP, which is no success, and what it asked for may or may not have happened.
 */
static void
scm_smc(uint64_t fn, uint64_t arginfo, uint64_t x2, uint64_t x3, uint64_t x4, uint64_t x5, struct scm_res *res)
{
	lck_mtx_t *lock = &pg_scm_lock ? &pg_scm_lock : (&so_scm_lock ? &so_scm_lock : &mp_scm_lock);
	const uint64_t t = mach_absolute_time();
	const uint32_t limit = scm_limit();
	for (unsigned busy = 0; busy < 20; busy++) {
		lck_mtx_lock(lock);
		scm_smc_raw(fn, arginfo, x2, x3, x4, x5, res);
		for (unsigned n = 0; res->a0 == SCM_WAITQ_SLEEP && n < 16; n++) {
			uint64_t call = res->a2;
			struct scm_res w = {0, 0, 0, 0};
			for (;;) {
				scm_smc_raw(SCM_FN(SCM_SVC_WAITQ, SCM_WAITQ_GET_CTX), 0, 0, 0, 0, 0, &w);
				if ((w.a0 == 0 && w.a2 == SCM_WAKE_ONE) || ms_since(t) >= limit) {
					break;
				}
				IOSleep(1);
			}
			if (w.a0 != 0 || w.a2 != SCM_WAKE_ONE) {
				break;                  /* never woken: not ours to resume */
			}
			scm_smc_raw(SCM_FN(SCM_SVC_WAITQ, SCM_WAITQ_RESUME), 1, call, 0, 0, 0, res);
		}
		lck_mtx_unlock(lock);
		if (res->a0 == SCM_WAITQ_SLEEP) {
			WUJI_LOG("mpss: SCM %#llx NOT FINISHED after %u ms (limit %u): given up\n", fn, ms_since(t), limit);
			return;
		}
		if ((int32_t)res->a0 != QCOM_SCM_V2_EBUSY || ms_since(t) >= limit) {
			return;
		}
		IOSleep(30);
	}
}

/* 0, EIO: TrustZone said no, ETIMEDOUT: it never finished. */
static int
scm_error(const struct scm_res *r)
{
	return r->a0 == SCM_WAITQ_SLEEP ? ETIMEDOUT : (r->a0 || r->a1) ? EIO : 0;
}

static void
pas_call(uint32_t cmd, uint32_t pas, struct scm_res *r)
{
	scm_smc(SCM_FN(QCOM_SCM_SVC_PIL, cmd), qcom_scm_args(1, 0, 0, 0), pas, 0, 0, 0, r);
}

/* ---- memory between HLOS and the modem (Linux qcom_scm_assign_mem) ---- */

struct owners {
	uint32_t n, vm[MP_MAX_VMS];
};

static int
assign_once(uint64_t pa, uint64_t size, const struct owners *from, const struct owners *to, struct scm_res *r)
{
	const uint32_t at = MP_LOW_ARGS;
	const uint64_t base = MP_LOW_PA + at;
	for (uint32_t o = 0; o < MP_ARG_END; o += 4) {
		wr32(mp_low, at + o, 0);
	}
	for (unsigned i = 0; i < from->n; i++) {
		wr32(mp_low, at + 4 * i, from->vm[i]);
	}
	wr32(mp_low, at + MP_ARG_MEM, (uint32_t)pa);
	wr32(mp_low, at + MP_ARG_MEM + 8, (uint32_t)size);
	for (unsigned i = 0; i < to->n; i++) {
		wr32(mp_low, at + MP_ARG_TO + 24 * i, to->vm[i]);
		wr32(mp_low, at + MP_ARG_TO + 4 + 24 * i, 6);   /* read, write */
	}
	wr32(mp_low, at + MP_ARG_MORE, 4 * from->n);
	wr32(mp_low, at + MP_ARG_MORE + 8, (uint32_t)(base + MP_ARG_TO));
	wr32(mp_low, at + MP_ARG_MORE + 16, 24 * to->n);
	scm_smc(SCM_FN(SCM_SVC_MP, SCM_MP_ASSIGN), SCM_ASSIGN_ARGS, base + MP_ARG_MEM, 16, base, base + MP_ARG_MORE, r);
	return scm_error(r);
}

/* TrustZone wants the current owners named exactly; a warm boot may have left others, so the known sets are tried in turn. ETIMEDOUT: a
 * call was never finished and the owner is unknown; no other set is tried on top of it. */
static int
assign(uint64_t pa, uint64_t size, bool share, bool give)
{
	static const struct owners hlos = {1, {MP_HLOS}}, msa = {1, {MP_MSA}}, both = {2, {MP_HLOS, MP_MSA}},
	    all = {3, {MP_HLOS, MP_MSA, MP_NAV}}, away = {2, {MP_MSA, MP_NAV}};
	static const struct owners *const buffer[] = {&hlos, &all, &both, &away, &msa}, *const dsm[] = {&hlos, &msa, &both};
	const struct owners *const *sets = share ? buffer : dsm, *const given = share ? &both : &msa;
	const unsigned count = share ? sizeof(buffer) / sizeof(buffer[0]) : sizeof(dsm) / sizeof(dsm[0]);
	struct scm_res r = {0, 0, 0, 0};
	int err = EIO;

	if (!mpss_may_assign(pa, size)) {
		return EINVAL;
	}
	NEXT("memory assignment (SCM 0xc/0x16) %#llx + %#llx %s", pa, size, !give ? kBack : share ? kShared : kToModem);
	/* on the way back what we gave comes first, then the others */
	for (unsigned i = give ? 1 : 0; i <= count && err == EIO; i++) {
		const struct owners *from = i ? sets[i - 1] : given;
		if (!give && i && from == given) {
			continue;
		}
		err = assign_once(pa, size, from, give ? given : &hlos, &r);
		WUJI_LOG("mpss: assign %#llx %s, from VMs %#x %#x %#x -> a0 %#llx a1 %#llx\n", pa, !give ? kBack : share ? kShared : kToModem,
		    from->vm[0], from->vm[1], from->vm[2], r.a0, r.a1);
	}
	return err;
}

/* ---- RPMh and the AOP ---- */

static int
arc_vote(const char *name, uint32_t level)
{
	uint32_t index = 0;
	const int err = wuji_rpmh_arc(name, level, &index);
	WUJI_LOG("mpss: ARC %s level %u -> index %u, %d\n", name, level, index, err);
	return err;
}

/* Commit, valid, no average, the peak: WujiAudioPas.c bcm_vote. */
static int
bcm_vote(const char *name, uint32_t peak)
{
	QcomRpmhResource r = {0};
	int err = wuji_rpmh_find(name, &r);
	if (!err) {
		const uint32_t value = (1u << 30) | (1u << 29) | (peak & 0x3fff);
		err = wuji_rpmh_write(&r.address, &value, 1, NULL);
	}
	WUJI_LOG("mpss: BCM %s peak %#x -> %d\n", name, peak, err);
	return err;
}

/* The modem's way to memory while it has no votes of its own: the top, which never lowers anybody's. Given up at its handover, as Linux
 * qcom_q6v5.c does (icc_set_bw to 0 in q6v5_handover_interrupt): kept until the restart it held the memory at 5333 MHz, 0.4 W more with
 * the display off. A vote that cannot be taken back costs that and nothing else: said (Sm8850Rpmh.c), tried again, not a failure. */
static int
bus_vote(struct mp_run *m, bool on)
{
	const uint32_t level = on ? UINT32_MAX : 0;
	m->held |= 1u << StBus;
	const int err = wuji_rpmh_vote(RpmhModem, kSh0, level);
	const int other = on && err ? 0 : wuji_rpmh_vote(RpmhModem, kMc0, level);
	if (!on && !err && !other) {
		m->held &= ~(1u << StBus);
	}
	return err ? err : other;
}

static void
qmp_kick(void *ctx)
{
	(void)ctx;
	wr32(mp_ipcc, QCOM_IPCC_SEND, qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP));
}

/* WujiAudioPas.c qmp_send, its lock too: the channel WujiGpu.c opened at boot is found open. */
extern lck_mtx_t wuji_aoss_lock;

static int
qmp_send_locked(const char *msg, uint64_t from, uint32_t limit)
{
	int st = QcomQmpOpen;
	if (!mp_qmp_open) {
		qcom_qmp_init(&mp_q, (volatile uint32_t *)mp_qmp, 0x400, qmp_kick, NULL);
		while ((st = qcom_qmp_step(&mp_q)) != QcomQmpOpen && st >= 0 && ms_since(from) < limit) {
			IOSleep(1);
		}
		if (st != QcomQmpOpen) {
			WUJI_LOG("mpss: AOSS QMP channel not open (state %d)\n", st);
			return ETIMEDOUT;
		}
		mp_qmp_open = true;
	}
	/* One of ours without an answer stays in the mailbox: its answer would else be taken for the next one's. That one waits for it, too. */
	bool sent = false;
	while ((st = qcom_qmp_step(&mp_q)) == QcomQmpSending || !sent) {
		if (ms_since(from) >= limit) {
			break;
		}
		if (st == QcomQmpOpen) {
			sent = true;
			if ((st = qcom_qmp_send(&mp_q, msg)) != QcomQmpSending) {
				break;
			}
		}
		IOSleep(1);
	}
	WUJI_LOG("mpss: QMP \"%s\" -> state %d, sent %d\n", msg, st, sent);
	return sent && st == QcomQmpOpen ? 0 : ETIMEDOUT;
}

/* One limit for the wait for the mailbox, its channel and the answer: when the modem is being stopped, what MP_DOWN_MS has left. */
static int
qmp_send(const char *msg)
{
	const uint64_t from = mach_absolute_time();
	const uint32_t now = ms_since(mp_stopping), end = mp_down_by - MP_RAILS_MS;
	const uint32_t limit = !mp_down_by ? MP_QMP_MS : now < end ? MIN(MP_QMP_MS, end - now) : 0;
	while (!lck_mtx_try_lock(&wuji_aoss_lock)) {
		if (ms_since(from) >= limit) {
			WUJI_LOG("mpss: QMP \"%s\": THE MAILBOX WAS NOT FREE in %u ms: not sent\n", msg, limit);
			return ETIMEDOUT;
		}
		IOSleep(1);
	}
	const int err = qmp_send_locked(msg, from, limit);
	lck_mtx_unlock(&wuji_aoss_lock);
	return err;
}

/* ---- firmware files: /private/var/ngpu/firmware/qcom/modem/{modem,modem_dtb}.{mdt,bNN}, the tablet's own, never in a repository;
 * beside them modem_pr/ and modem_oem/, the configuration it reads over TFTP ---- */

static int
file_open(const char *name, vnode_t *vp, uint64_t *size)
{
	char path[256];
	struct vnode_attr va;
	vfs_context_t ctx = vfs_context_kernel();

	snprintf(path, sizeof(path), kPathFmt, kFwRoot, kDir, name);
	int err = vnode_open(path, FREAD, 0, 0, vp, ctx);
	if (err) {
		return err;
	}
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_data_size);
	err = vnode_getattr(*vp, &va, ctx);
	*size = va.va_data_size;
	if (!err && vnode_vtype(*vp) != VREG) {
		err = EINVAL;
	}
	if (err) {
		vnode_close(*vp, FREAD, ctx);
	}
	return err;
}

static int
file_read(vnode_t vp, uint32_t at, uint8_t *to, uint32_t n)
{
	int resid = 0;
	const int err = vn_rdwr(UIO_READ, vp, (caddr_t)to, (int)n, (off_t)at, UIO_SYSSPACE, IO_NOAUTH,
	    vfs_context_ucred(vfs_context_kernel()), &resid, vfs_context_proc(vfs_context_kernel()));
	return err ? err : resid ? EIO : 0;
}

/* The segment's file, open, its size checked. */
static int
seg_open(const char *base, unsigned i, uint32_t want, vnode_t *vp)
{
	char name[32];
	uint64_t size = 0;

	snprintf(name, sizeof(name), kSegFmt, base, i);
	const int err = file_open(name, vp, &size);
	if (err) {
		WUJI_LOG("mpss: %s: %d\n", name, err);
		return err;
	}
	if (size != want) {
		WUJI_LOG("mpss: %s: %llu bytes, the header says %u\n", name, (unsigned long long)size, want);
		vnode_close(*vp, FREAD, vfs_context_kernel());
		return EINVAL;
	}
	return 0;
}

static int
image_open(const char *base, uint64_t pa, uint64_t size, struct mpss_image *m, uint8_t **mdt, size_t *bytes)
{
	char name[32];
	snprintf(name, sizeof(name), kMdtFmt, base);
	int err = wuji_audio_file(kDir, name, mdt, bytes);
	if (err) {
		WUJI_LOG("mpss: %s: %d (staged under %s/%s?)\n", name, err, kFwRoot, kDir);
		return err;
	}
	err = mpss_image_parse(*mdt, *bytes, pa, size, m);
	if (err || *bytes > MP_LOW_SLOT) {
		WUJI_LOG("mpss: %s: refused, check %d (%lu bytes)\n", name, err, (unsigned long)*bytes);
		return EINVAL;
	}
	for (unsigned i = 0; i < m->phnum; i++) {
		vnode_t vp = NULL;
		if (!mpss_loadable(&m->ph[i]) || !m->ph[i].filesz) {
			continue;
		}
		if ((err = seg_open(base, i, m->ph[i].filesz, &vp))) {
			return err;
		}
		vnode_close(vp, FREAD, vfs_context_kernel());
	}
	WUJI_LOG("mpss: %s: %u headers, loads %#llx + %#llx, all files there\n", name, m->phnum, pa, m->span);
	return 0;
}

/* Aligned 32-bit stores only (Device memory): bytes, then zeroes up to zero_to. */
static void
carve_store(volatile uint32_t *dst, const uint8_t *src, uint32_t bytes, uint32_t zero_to)
{
	uint32_t w = 0;
	for (; w < bytes; w += 4) {
		uint32_t v = 0;
		memcpy(&v, src + w, MIN(4u, bytes - w));
		dst[w / 4] = v;
	}
	for (; w < zero_to; w += 4) {
		dst[w / 4] = 0;
	}
}

#define MP_CHUNK (1u << 20)              /* modem.b08 is 43 MB: read in pieces */

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
/* modemst1, modemst2, fsg, fsc: this tablet's (Android's /dev/block/by-name, 2026-12-22) */
static const size_t kFsSize[MP_FILES] __attribute__((section("__DATA_CONST,__const"))) = {0x400000, 0x400000, 0x400000, 0x20000};
MP_STR(kTwice, "read twice, the same");

/* =1: only where they are. =3 and up: whole, into memory of ours, which run_through() clears and frees however this ends. */
static int
fs_read(struct mp_run *m)
{
	uint8_t *to[MP_FILES];
	const bool whole = m->value >= 3;
	for (unsigned i = 0; i < MP_FILES && whole; i++) {
		to[i] = m->file[i].data = (uint8_t *)IOMallocData(kFsSize[i]);
		if (!to[i]) {
			return ENOMEM;
		}
		m->file[i].size = kFsSize[i];
	}
	const uint64_t from = mach_absolute_time();
	const int err = wuji_ufs_modem_read(whole ? to : NULL, kFsSize);
	m->fs_lost = err == ETIMEDOUT;
	if (err) {
		WUJI_LOG("mpss: fs: NOT READ: %d after %u ms\n", err, ms_since(from));
		return err;
	}
	WUJI_LOG("mpss: fs: %lu, %lu, %lu, %lu bytes, %s, %u ms\n", (unsigned long)kFsSize[0], (unsigned long)kFsSize[1],
	    (unsigned long)kFsSize[2], (unsigned long)kFsSize[3], whole ? kTwice : kThere, ms_since(from));
	return 0;
}
#endif

static int
seg_load(const char *base, unsigned i, const struct mpss_phdr *p, vm_offset_t dst, uint8_t *chunk)
{
	vnode_t vp = NULL;
	int err = p->filesz ? seg_open(base, i, p->filesz, &vp) : 0;
	if (err) {
		return err;
	}
	for (uint32_t at = 0; at < p->filesz && !err; at += MP_CHUNK) {
		const uint32_t n = MIN(MP_CHUNK, p->filesz - at);
		err = file_read(vp, at, chunk, n);
		if (!err) {
			carve_store((volatile uint32_t *)(dst + at), chunk, n, 0);
		}
	}
	if (vp) {
		vnode_close(vp, FREAD, vfs_context_kernel());
	}
	if (!err) {
		const uint32_t from = (p->filesz + 3) & ~3u;
		carve_store((volatile uint32_t *)(dst + from), NULL, 0, p->memsz > from ? p->memsz - from : 0);
	}
	return err;
}

/* init_image, mem_setup, then the segments (Linux qcom_mdt_pas_init, qcom_mdt_load_no_init). */
static int
image_load(const char *base, uint32_t pas, uint64_t pa, const struct mpss_image *m, const uint8_t *mdt, size_t bytes, uint32_t low)
{
	struct scm_res r = {0, 0, 0, 0};
	int err = 0;

	carve_store((volatile uint32_t *)(mp_low + low), mdt, (uint32_t)bytes, MP_LOW_SLOT);
	settle();
	NEXT("pas %#x init_image (SCM 2/1), header at %#llx", pas, MP_LOW_PA + low);
	scm_smc(SCM_FN(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE), qcom_scm_args(2, 0, QCOM_SCM_RW, 0), pas, MP_LOW_PA + low, 0, 0, &r);
	WUJI_LOG("mpss: pas %#x init_image -> a0 %#llx (%d) a1 %#llx\n", pas, r.a0, (int)(int32_t)r.a0, r.a1);
	if (r.a0 || r.a1) {
		return EIO;
	}
	NEXT("pas %#x mem_setup (SCM 2/2) %#llx + %#llx", pas, pa, m->span);
	scm_smc(SCM_FN(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP), qcom_scm_args(3, 0, 0, 0), pas, pa, m->span, 0, &r);
	WUJI_LOG("mpss: pas %#x mem_setup -> a0 %#llx a1 %#llx\n", pas, r.a0, r.a1);
	if (r.a0 || r.a1) {
		return EIO;
	}
	const vm_size_t size = (vm_size_t)((m->span + PAGE_MASK) & ~(uint64_t)PAGE_MASK);
	NEXT("first access to the carveout %#llx + %#lx", pa, (unsigned long)size);
	uint8_t *chunk = (uint8_t *)IOMallocData(MP_CHUNK);
	const vm_offset_t dev = chunk ? ml_io_map_unmappable((vm_offset_t)pa, size, VM_WIMG_IO) : 0;
	if (!dev) {
		if (chunk) {
			IOFreeData(chunk, MP_CHUNK);
		}
		return ENOMEM;
	}
	const uint64_t t = mach_absolute_time();
	for (unsigned i = 0; i < m->phnum && !err; i++) {
		if (mpss_loadable(&m->ph[i])) {
			err = seg_load(base, i, &m->ph[i], dev + (vm_offset_t)mpss_seg_offset(m, i), chunk);
		}
	}
	settle();
	ml_io_unmap(dev, size);
	IOFreeData(chunk, MP_CHUNK);
	WUJI_LOG("mpss: %s: segments copied: %d (%u ms)\n", base, err, ms_since(t));
	return err;
}

static int
pas_auth(uint32_t pas)
{
	struct scm_res r = {0, 0, 0, 0};
	NEXT("pas %#x auth_and_reset (SCM 2/5)", pas);
	const uint64_t t = mach_absolute_time();
	pas_call(QCOM_SCM_PAS_AUTH_AND_RESET, pas, &r);
	WUJI_LOG("mpss: pas %#x auth_and_reset -> a0 %#llx a1 %#llx (%u ms)\n", pas, r.a0, r.a1, ms_since(t));
	return scm_error(&r);
}

static int
pas_off(uint32_t pas)
{
	struct scm_res r = {0, 0, 0, 0};
	pas_call(QCOM_SCM_PAS_SHUTDOWN, pas, &r);
	WUJI_LOG("mpss: pas %#x shutdown -> a0 %#llx a1 %#llx\n", pas, r.a0, r.a1);
	return scm_error(&r);
}

/* ---- SMEM ---- */

static volatile uint8_t *
item(uint16_t id, uint32_t *size)
{
	uint32_t at = 0;
	return qcom_smem_find(&mp_sm, &mp_part, id, &at, size) ? NULL : mp_sm.base + at;
}

/* The hardware mutex bounded and with owner value 1, as WujiAudio.cpp lockSmem. */
static volatile uint8_t *
item_make(uint16_t id, uint32_t want)
{
	uint32_t size = 0;
	unsigned tries = 0;
	for (; tries < 1000; tries++) {
		wr32(mp_mutex, 0, 1);
		if (*(volatile uint32_t *)mp_mutex == 1) {
			break;
		}
		delay(10);
	}
	if (tries == 1000) {
		WUJI_LOG("mpss: the SMEM mutex is not free\n");
		return NULL;
	}
	const int rc = qcom_smem_alloc(&mp_sm, &mp_part, id, want);
	wr32(mp_mutex, 0, 0);
	volatile uint8_t *at = rc == QcomSmemOk || rc == QcomSmemExists ? item(id, &size) : NULL;
	if (!at || size < want) {
		WUJI_LOG("mpss: SMEM item %u: %d (%u bytes)\n", id, rc, size);
		return NULL;
	}
	return at;
}

/* What the modem gives as the reason for its end is its own text, whatever that may hold: only which of these are in it is told. */
static const char kCrashWords[][9] __attribute__((section("__DATA_CONST,__const"))) = {"SFR Init", "wdog", "EFS", "rmts", "tftp", "mcfg", "rfc",
	"glink", "ipa", "gsi", "qmi", "uim", "lte", "nr5g", "memory", "assert", "fatal", "timeout"};

static void
crash_reason(void)
{
	QcomSmemPartition global;
	uint32_t at = 0, size = 0;
	char text[96], known[160] = "";
	size_t n = 0;

	if (qcom_smem_partition(&mp_sm, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
	    qcom_smem_find(&mp_sm, &global, MP_ITEM_CRASH, &at, &size)) {
		volatile uint8_t *own = item(MP_ITEM_CRASH, &size);
		if (!own) {
			WUJI_LOG("mpss: no crash reason item\n");
			return;
		}
		at = (uint32_t)(own - mp_sm.base);
	}
	for (; n < sizeof(text) - 1 && n < size; n++) {
		if (!(text[n] = (char)mp_sm.base[at + n])) {
			break;
		}
	}
	for (unsigned w = 0; w < sizeof(kCrashWords) / sizeof(kCrashWords[0]); w++) {
		const size_t length = strlen(kCrashWords[w]);
		for (size_t i = 0; i + length <= n; i++) {
			if (!strncasecmp(text + i, kCrashWords[w], length)) {
				strlcat(known, " ", sizeof(known));
				strlcat(known, kCrashWords[w], sizeof(known));
				break;
			}
		}
	}
	WUJI_LOG("mpss: crash reason, %u characters:%s\n", (unsigned)n, known[0] ? known : " no word that is known");
}

/* ---- the link: SMP2P state, GLINK, QRTR, and our services on it: rmtfs, and for =3 TFTP and the service locator ---- */

/* Cleared although nobody reads it again. */
static void
wipe(void *p, size_t n)
{
	memset(p, 0, n);
	__asm__ volatile ("" : : "r" (p) : "memory");
}

static void
ring(uint32_t signal)
{
	wr32(mp_ipcc, QCOM_IPCC_SEND, qcom_ipcc_id(MP_IPCC_CLIENT, signal));
}

static void
glink_kick(void *ctx)
{
	(void)ctx;
	ring(QCOM_IPCC_SIGNAL_GLINK_QMP);
}

static int
qrtr_out(void *ctx, const uint8_t *packet, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	struct mp_packet *p = &m->queue[(m->q_head + m->q_count) % MP_QUEUE];
	uint8_t *big = NULL;
	if (m->q_count == MP_QUEUE || (length > sizeof(p->data) && !(big = (uint8_t *)IOMallocData(length)))) {
		m->q_lost++;
		return -1;
	}
	if (!m->q_count++) {
		m->queued_at = mach_absolute_time();
	}
	p->length = length;
	p->big = big;
	memcpy(big ? big : p->data, packet, length);
	return 0;
}

static void
queue_pop(struct mp_run *m)
{
	struct mp_packet *p = &m->queue[m->q_head];
	wipe(p->big ? p->big : p->data, p->length);     /* the numbers of a card's application, an APN, the modem's files */
	if (p->big) {
		IOFreeData(p->big, p->length);
		p->big = NULL;
	}
	m->q_head = (m->q_head + 1) % MP_QUEUE;
	m->q_count--;
}

/* The optional TLV of an answer; returns its length. */
static uint32_t
answer_tlv(uint8_t *out, uint64_t value, uint8_t size)
{
	out[0] = 0x10;
	out[1] = size;
	out[2] = 0;
	memcpy(out + 3, &value, size);
	return 3u + size;
}

/* RW_IOVEC: pieces {sector, physical address, sectors} between a file's copy and the shared buffer. Returns the QMI error. */
static uint8_t
rmtfs_move(struct mp_run *m, unsigned file, const QcomQmiMessage *msg)
{
	uint32_t way_size = 0, size = 0;
	uint64_t total = 0;
	const uint8_t *way = qcom_qmi_tlv(msg, 2, &way_size), *list = qcom_qmi_tlv(msg, 3, &size);

	if (!way || way_size != 1 || !list || !size || size != 1 + 12u * list[0]) {
		return 2;
	}
	settle();                       /* what the modem wrote before it asked */
	for (unsigned i = 0; i < list[0]; i++) {
		uint32_t piece[3];
		memcpy(piece, list + 1 + 12 * i, sizeof(piece));
		const uint64_t from = (uint64_t)piece[0] * MP_SECTOR, bytes = (uint64_t)piece[2] * MP_SECTOR;
		const uint64_t at = (uint64_t)piece[1] - MP_RMTFS_PA;
		/* The buffer is mapped as Device memory: an unaligned access would panic. More in all than the buffer holds makes no sense
		 * and would take us past the time limits; so would copies while the modem is being shut down. */
		if (piece[1] < MP_RMTFS_PA || at + bytes > MP_RMTFS_SIZE || (at & 3) || from + bytes > m->file[file].size ||
		    (total += bytes) > MP_RMTFS_SIZE || ms_since(m->started) >= MP_STOP_MS) {
			return 1;
		}
		volatile uint32_t *shared = (volatile uint32_t *)(m->shared + (vm_offset_t)at);
		uint8_t *copy = m->file[file].data + from;
		if (!way[0]) {
			carve_store(shared, copy, (uint32_t)bytes, 0);
			continue;
		}
		for (uint32_t w = 0; w < bytes; w += 4) {
			const uint32_t v = shared[w / 4];
			memcpy(copy + w, &v, 4);
		}
	}
	settle();                       /* all of it there before the answer */
	if (way[0]) {
		m->file[file].writes++;
	} else {
		m->file[file].reads++;
		m->file[file].bytes += total;
	}
	return 0;
}

/* =3: one request (file: the one an OPEN names, or none). Returns the QMI error (1 internal, 2 malformed); an answer's TLV goes to out. */
static uint8_t
rmtfs_serve(struct mp_run *m, uint32_t node, const QcomQmiMessage *msg, int file, uint8_t *out, uint32_t *extra)
{
	uint32_t size = 0, id = 0;
	const uint8_t *value = qcom_qmi_tlv(msg, msg->message == 4 ? 2 : 1, &size);

	if (msg->message == 1) {         /* OPEN: again by the same node, the same handle */
		unsigned found = MP_HANDLES;
		for (unsigned i = 0; i < MP_HANDLES; i++) {
			if (m->handle[i].used && m->handle[i].node == node && m->handle[i].file == file) {
				found = i;
				break;
			}
			if (!m->handle[i].used && found == MP_HANDLES) {
				found = i;
			}
		}
		if (file < 0 || file >= (int)MP_FILES || found == MP_HANDLES) {
			return 1;
		}
		m->handle[found].used = true;
		m->handle[found].file = (uint8_t)file;
		m->handle[found].node = node;
		m->file[file].opened = true;
		*extra = answer_tlv(out, found, 4);
		return 0;
	}
	if (!value || size != 4) {
		return 2;
	}
	memcpy(&id, value, 4);
	if (msg->message == 4) {         /* ALLOC_BUFF: a size, always the one buffer */
		if (id > MP_RMTFS_SIZE) {
			return 1;
		}
		*extra = answer_tlv(out, MP_RMTFS_PA, 8);
		return 0;
	}
	if (id >= MP_HANDLES || !m->handle[id].used || m->handle[id].node != node) {
		return 1;
	}
	switch (msg->message) {
	case 2:                         /* CLOSE */
		m->handle[id].used = false;
		return 0;
	case 3:
		return rmtfs_move(m, m->handle[id].file, msg);
	case 5:                         /* GET_DEV_ERROR: none */
		*extra = answer_tlv(out, 0, 1);
		return 0;
	}
	return 1;
}

static void
rmtfs_request(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	QcomQmiMessage msg;
	uint8_t answer[MPSS_REFUSAL_BYTES + 11], error = 1;
	uint32_t extra = 0;
	int file = -1;

	if (qcom_qmi_parse(data, length, &msg) || msg.type != QCOM_QMI_REQUEST) {
		return;
	}
	if (msg.message == 1) {          /* open: TLV 1 is the name */
		uint32_t size = 0;
		const uint8_t *path = qcom_qmi_tlv(&msg, 1, &size);
		file = mpss_known_path(path, size, kPaths, sizeof(kPaths) / sizeof(kPaths[0]));
	} else {
		m->others++;
	}
	if (m->value >= 3) {
		error = rmtfs_serve(m, node, &msg, file, answer + MPSS_REFUSAL_BYTES, &extra);
	}
	if (msg.message == 1 && m->opens++ < 8) {
		WUJI_LOG("mpss: RMTFS: the modem opens %s after %u ms: %s\n", file < 0 ? kOther : kPaths[file], ms_since(m->started),
		    error ? kNone : kGiven);
	} else if (m->value >= 3 && error && m->refused++ < MP_RMTFS_LINES) {
		WUJI_LOG("mpss: RMTFS: request %u refused: %u\n", msg.message, error);
	}
	if (!m->asked) {
		m->asked = true;
		m->asked_at = mach_absolute_time();
	}
	mpss_refusal(answer, msg.transaction, msg.message);
	if (!error) {
		answer[10] = 0;
	}
	answer[12] = error;
	answer[5] = (uint8_t)(answer[5] + extra);
	(void)qcom_qrtr_send_data(q, port, node, from, answer, MPSS_REFUSAL_BYTES + extra);
}

/* ---- =3, service 4096: the modem's configuration over TFTP ---- */

/* A block at a time is read, whatever the file's size: 18.8 MB at once would fit the time limits, but not again for each piece asked for. */
static int
tftp_open(void *ctx, const char *path, void **file, uint32_t *size)
{
	vnode_t vp = NULL;
	uint64_t bytes = 0;
	(void)ctx;
	const int err = file_open(path, &vp, &bytes);
	if (err) {
		return err;
	}
	if (bytes > UINT32_MAX) {
		vnode_close(vp, FREAD, vfs_context_kernel());
		return EFBIG;
	}
	*file = vp;
	*size = (uint32_t)bytes;
	return 0;
}

static int
tftp_read(void *ctx, void *file, uint32_t at, uint8_t *to, uint32_t length)
{
	(void)ctx;
	return file_read((vnode_t)file, at, to, length);
}

static void
tftp_close(void *ctx, void *file)
{
	(void)ctx;
	vnode_close((vnode_t)file, FREAD, vfs_context_kernel());
}

static uint8_t *
tftp_alloc(void *ctx, uint32_t size)
{
	(void)ctx;
	return (uint8_t *)IOMallocData(size);
}

static void
tftp_free(void *ctx, uint8_t *data, uint32_t size)
{
	(void)ctx;
	IOFreeData(data, size);
}

/* The files it writes, or asks for although they are not there: so far always these. */
static const char kTftpNames[][28] __attribute__((section("__DATA_CONST,__const"))) = {"readwrite/server_check.txt", "readwrite/mcfg.tmp",
	"readwrite/cafi_db_1", "readwrite/cafi_db_2", "mcfg_hw/mbn_hw_diff.bin", "mcfg_hw/hw_configs_info", "rf/rf_static_998_00_00.mbn"};

/* A line for each file read or written, and another should it end well once and badly once; the same again is only counted. The modem
 * chooses the name: it is told if it is one of kTftpNames or a file that our firmware has. */
static void
tftp_done(void *ctx, int writing, const char *path, uint32_t bytes, int result, uint32_t code)
{
	struct mp_run *m = (struct mp_run *)ctx;
	const char *last = path ? path : kBadPath, *name = last;    /* name: the last two components */
	uint32_t hash = 2166136261u ^ (writing ? 1 : 0) ^ (result == QcomTftpOk ? 2 : 0);

	m->tftp_requests++;
	for (const char *c = last; *c; c++) {
		hash = (hash ^ (uint8_t)*c) * 16777619u;
		if (*c == '/') {
			name = last;
			last = c + 1;
		}
	}
	for (unsigned i = 0; i < m->tftp_lines; i++) {
		if (m->tftp_seen[i] == hash) {
			m->tftp_again++;
			return;
		}
	}
	if (m->tftp_lines == MP_TFTP_LINES) {
		m->tftp_hidden++;
		return;
	}
	m->tftp_seen[m->tftp_lines++] = hash;
	const bool own = path && !strncmp(path, kReadWrite, sizeof(kReadWrite) - 1);
	bool known = !path || (!own && !writing && result == QcomTftpOk);
	for (unsigned i = 0; !known && i < sizeof(kTftpNames) / sizeof(kTftpNames[0]); i++) {
		known = !strcmp(name, kTftpNames[i]);
	}
	WUJI_LOG("mpss: TFTP %s %s: %u bytes, %s (%u) after %u ms\n", writing ? kWrite : kRead, known ? name : own ? kItsOwn : kOther, bytes, kTftpResults[result],
	    code, ms_since(m->started));
}

static const QcomTftpOwner kTftpOwner __attribute__((section("__DATA_CONST,__const"))) = {tftp_open, tftp_read, tftp_close, tftp_alloc,
	tftp_free, tftp_done};

static void
tftp_request(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	(void)q;
	(void)port;
	qcom_tftp_request(&m->tftp, node, from, data, length, ms_since(m->started));
}

/* ---- =3 and up: the two questions ---- */

static void
question_ask(struct mp_run *m, uint32_t service, uint32_t node, uint32_t port)
{
	for (unsigned i = 0; i < MP_QUESTIONS; i++) {
		if (kQuestions[i].service != service || m->question[i].asked) {
			continue;
		}
		const uint16_t number = (uint16_t)(m->question_from + i + 1);
		const uint8_t ask[QCOM_QMI_HEADER] = {QCOM_QMI_REQUEST, (uint8_t)number, (uint8_t)(number >> 8), kQuestions[i].message, 0, 0, 0};
		m->question[i].node = node;
		m->question[i].port = port;
		m->question[i].asked = !qcom_qrtr_send_data(&m->qrtr, MP_QMI_PORT, node, port, ask, sizeof(ask));
	}
}

/* =4 and up: a service that has just come knows nothing yet: it is asked later. One that went is not asked. */
static void
question_service(struct mp_run *m, uint32_t type, const uint32_t w[4])
{
	for (unsigned i = 0; i < MP_QUESTIONS; i++) {
		if (kQuestions[i].service != w[0]) {
			continue;
		}
		if (type == QCOM_QRTR_NEW_SERVER && !m->question[i].due) {
			m->question[i].node = w[2];
			m->question[i].port = w[3];
			m->question[i].due = ms_since(m->started) + MP_FIRST_ASK_MS;
		} else if (type == QCOM_QRTR_DEL_SERVER && m->question[i].node == w[2] && m->question[i].port == w[3]) {
			m->question[i].due = 0;
		}
	}
}

/* =4 and up: each service asked when it is due; the answer to the one before is not waited for. */
static void
questions_due(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started);
	for (unsigned i = 0; i < MP_QUESTIONS; i++) {
		if (m->question[i].due && now >= m->question[i].due) {
			m->question[i].asked = m->question[i].answered = false;
			question_ask(m, kQuestions[i].service, m->question[i].node, m->question[i].port);
			m->question[i].due = now + MP_ASK_AGAIN_MS;
		}
	}
}

/* UIM's card status: four 16-bit indices, the slots' count; each slot: the card's state, 4 bytes, the applications' count; each
 * application: type, state, 4 bytes, an ID with its length, 7 bytes (libqmi; IH mpss.c uim_receive). Only the states are printed;
 * *sum: another number for other lines. */
static bool
card_look(const uint8_t *v, uint32_t size, bool tell, uint32_t *sum)
{
	uint32_t at = 9;
	if (size < at || v[8] > 8) {
		return false;
	}
	for (unsigned slot = 0; slot < v[8]; slot++) {
		if (at + 6 > size || v[at + 5] > 8) {
			return false;
		}
		const unsigned apps = v[at + 5];
		*sum = ((*sum ^ v[at]) * 16777619u ^ apps) * 16777619u;
		if (tell) {
			WUJI_LOG("mpss: UIM: slot %u: card state %u, %u applications\n", slot + 1, v[at], apps);
		}
		at += 6;
		for (unsigned a = 0; a < apps; a++) {
			if (at + 7 > size || at + 14 + v[at + 6] > size) {
				return false;
			}
			*sum = (*sum ^ v[at + 1]) * 16777619u;
			if (tell) {
				WUJI_LOG("mpss: UIM: slot %u application %u: state %u\n", slot + 1, a + 1, v[at + 1]);
			}
			at += 14u + v[at + 6];
		}
	}
	return true;
}

static bool
card_status(const uint8_t *v, uint32_t size)
{
	uint32_t sum = 0;
	return card_look(v, size, true, &sum);
}

static void
question_answered(struct mp_run *m, uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	QcomQmiMessage msg;
	uint32_t size = 0;
	uint16_t result[2] = {1, 0};            /* failed; the error */

	if (qcom_qmi_parse(data, length, &msg) || msg.type != QCOM_QMI_RESPONSE || msg.transaction <= m->question_from ||
	    msg.transaction > m->question_from + MP_QUESTIONS) {
		return;
	}
	const unsigned i = msg.transaction - m->question_from - 1u;
	if (!m->question[i].asked || m->question[i].answered || m->question[i].node != node || m->question[i].port != port ||
	    msg.message != kQuestions[i].message) {
		return;
	}
	m->question[i].answered = true;
	park_mark(m, ParkAnswer);
	const uint8_t *value = qcom_qmi_tlv(&msg, 2, &size);
	if (value && size == 4) {
		memcpy(result, value, 4);
	}
	value = qcom_qmi_tlv(&msg, i == MP_DMS ? 1 : 0x10, &size);
	if (m->value > 3) {                     /* asked again and again: only news */
		uint32_t sum = 2166136261u ^ (result[0] ? 0x10000u | result[1] : 0);
		if (!result[0] && value && i == MP_UIM) {
			(void)card_look(value, size, false, &sum);
		} else if (!result[0] && value && size == 1) {
			sum = (sum ^ value[0]) * 16777619u;
		}
		if (m->question[i].told == sum) {
			return;
		}
		m->question[i].told = sum;
	}
	if (result[0]) {
		WUJI_LOG("mpss: service %u does not say: error %u\n", kQuestions[i].service, result[1]);
		return;
	}
	if (value && i == MP_DMS && size == 1) {
		WUJI_LOG("mpss: DMS: operating mode %u\n", value[0]);
	} else if (!value || i == MP_DMS || !card_status(value, size)) {
		WUJI_LOG("mpss: service %u: an answer we cannot read\n", kQuestions[i].service);
	}
}

/* ---- =4 and up: the IPA beside the modem ---- */

/* What the modem's IPA driver asks of ours. */
static void
ipa_request(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	QcomQmiMessage msg;
	uint8_t answer[IPA_ANSWER_BYTES];
	unsigned rules = 0;

	if (qcom_qmi_parse(data, length, &msg) || msg.type != QCOM_QMI_REQUEST) {
		return;
	}
	const uint32_t n = ipa_answer(&msg, answer, &rules), now = ms_since(m->started);
	const bool known = !answer[10], sent = !qcom_qrtr_send_data(q, port, node, from, answer, n);
	m->ipa.rules += rules;
	if (!known) {
		m->ipa.unknown++;
	}
	if (m->ipa.requests++ < MP_RMTFS_LINES) {
		TELL("IPA service: request %#x, %u rules, after %u ms: %s", msg.message, rules, now, known ? kTftpOk : kTftpRefused);
	}
	if (msg.message == IpaRegister && sent) {
		m->ipa.registered = true;
		m->ipa.to_node = node;
		m->ipa.to_port = from;
	} else if (msg.message == IpaDriverUp && !m->ipa.up) {
		m->ipa.up = true;
		m->ipa.up_at = now;
	}
}

/* The answer to our INIT_DRIVER. */
static void
ipa_answered(struct mp_run *m, uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	QcomQmiMessage msg;
	uint32_t size = 0;
	uint16_t result[2] = {1, 0};

	if (qcom_qmi_parse(data, length, &msg) || msg.type != QCOM_QMI_RESPONSE || msg.transaction != m->ipa.number ||
	    msg.message != IpaInitDriver || !m->ipa.sent || m->ipa.accepted || node != m->ipa.node || port != m->ipa.port) {
		return;
	}
	const uint8_t *value = qcom_qmi_tlv(&msg, 2, &size);
	if (value && size == 4) {
		memcpy(result, value, 4);
	}
	TELL("INIT_DRIVER result %u, error %u, after %u ms", result[0], result[1], ms_since(m->started));
	m->ipa.accepted = !result[0];
	m->ipa.sent = m->ipa.accepted;          /* refused: ipa_handshake() stops at this */
}

static void cell_back(struct mp_run *m, unsigned step);
static int cell_turn(struct mp_run *m), cell_trouble(struct mp_run *m, int err);
static void queue_send(struct mp_run *m);

/* The modem's IPA service is gone, and what was agreed with it: the next one is told afresh. The IPA stays set up, our answer stands. */
static void
ipa_forget(struct mp_run *m)
{
	m->ipa.port = 0;
	m->ipa.sent = m->ipa.accepted = m->ipa.registered = m->ipa.complete = false;
	m->ipa.sent_at = 0;
	m->ipa.waits_from = ms_since(m->started);
	cell_back(m, CellCard);
}

/* The modem's IPA service has come or gone. */
static void
ipa_service_moved(struct mp_run *m, uint32_t type, const uint32_t w[4])
{
	if (w[0] != IPA_QMI_SERVICE || w[1] != IPA_QMI_MODEMS) {
		return;
	}
	if (type == QCOM_QRTR_NEW_SERVER) {
		if (m->ipa.port && (w[2] != m->ipa.node || w[3] != m->ipa.port)) {
			ipa_forget(m);
		}
		m->ipa.node = w[2];
		m->ipa.port = w[3];
	} else if (w[2] == m->ipa.node && w[3] == m->ipa.port) {
		ipa_forget(m);
	}
}

/* Our answer or INIT_DRIVER, whichever is first, lets the modem loose on the IPA: is it still as it was set up? */
static int
ipa_loosen(struct mp_run *m)
{
	const int err = m->ipa.loose ? 0 : wuji_ipa_watch();

	if (!err) {
		wuji_ipa_let_go();
		m->ipa.loose = true;
	}
	return err;
}

/* =5 and up, once the IPA is set up: plan C1 to C7, except that nothing waits for C1. In experiment 4 the modem did not ask for the clock
 * in 12 s, and ios-hyper sends INIT_DRIVER as soon as the modem's service is there; the question is answered when it comes, if it does.
 * Each step once; 0, or why the modem is to be stopped. */
static int
ipa_handshake(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started);
	int err;

	if (!m->ipa.loose && m->q_count) {
		return 0;                       /* our service has to be announced first */
	}
	if ((m->ipa.theirs & 1) && !m->ipa.answered) {
		NEXT("the modem's question answered with 3: the IPA's clock is on");
		if ((err = ipa_loosen(m))) {
			return err;
		}
		m->ipa.answered = true;
		m->ipa.waits_from = ms_since(m->started);
		(void)qcom_smp2p_update(&m->p2p, m->ipa.entry, 3, 3);
		ring(QCOM_IPCC_SIGNAL_SMP2P);
		TELL("answered 3 after %u ms", m->ipa.waits_from);
		return 0;
	}
	if (!m->ipa.sent_at) {
		if (m->ipa.item && m->ipa.item_size != IPA_SMEM_ITEM_BYTES) {
			TELL("INIT_DRIVER NOT SENT: SMEM item %u of %u bytes, not %u", IPA_SMEM_ITEM, m->ipa.item_size, IPA_SMEM_ITEM_BYTES);
			return ERANGE;          /* both sides would use what is not of it */
		}
		if (m->ipa.port) {              /* its SMEM item comes only after it has heard this (55th start): not waited for */
			uint8_t init[IPA_INIT_BYTES];
			const uint32_t n = ipa_init_driver(init, ++m->ipa.number, wuji_ipa_offset(), m->ipa.item);
			NEXT("INIT_DRIVER to the modem's IPA service");
			if ((err = ipa_loosen(m))) {
				return err;
			}
			TELL("INIT_DRIVER %u of %u bytes, SMEM item %u %s", m->ipa.number, n, IPA_SMEM_ITEM, m->ipa.item ? kThere : kMissing);
			m->ipa.sent = true;
			m->ipa.sent_at = ms_since(m->started);
			return qcom_qrtr_send_data(&m->qrtr, MP_IPA_ASK_PORT, m->ipa.node, m->ipa.port, init, n) ? EIO : 0;
		}
		if (now - m->ipa.waits_from < MP_SERVICE_MS) {
			return 0;
		}
		TELL("INIT_DRIVER NOT SENT: the modem's IPA service %s, SMEM item %u %s", kMissing, IPA_SMEM_ITEM, m->ipa.item ? kThere : kMissing);
		return ETIMEDOUT;
	}
	if (!m->ipa.accepted) {
		if (m->ipa.sent && now - m->ipa.sent_at < MP_INIT_MS) {
			return 0;
		}
		TELL("INIT_DRIVER %s", m->ipa.sent ? kTftpNoAnswer : kTftpRefused);
		return m->ipa.sent ? ETIMEDOUT : EIO;
	}
	if (m->ipa.registered && !m->ipa.complete) {
		uint8_t done[IPA_RESULT_BYTES];
		ipa_result(done, QCOM_QMI_INDICATION, 0, IpaInitComplete, 0);
		m->ipa.complete = !qcom_qrtr_send_data(&m->qrtr, MP_IPA_PORT, m->ipa.to_node, m->ipa.to_port, done, sizeof(done));
		TELL("INIT_COMPLETE sent %d, after %u ms", m->ipa.complete, now);
		return m->ipa.complete ? 0 : EIO;
	}
	return 0;
}

/* Ten times a second. */
static int
ipa_look(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started);

	if (!m->ipa.item) {
		volatile uint8_t *at = item(IPA_SMEM_ITEM, &m->ipa.item_size);
		if (at) {
			m->ipa.item = (uint32_t)(MP_SMEM_PA + (uint64_t)(at - mp_sm.base));
			TELL("SMEM item %u: present, %u bytes, after %u ms", IPA_SMEM_ITEM, m->ipa.item_size, now);
		}
	}
	if (!mp_quiet && now - m->ipa.alive >= MP_ALIVE_MS) {
		m->ipa.alive = now;
		TELL("alive after %u ms: slave-kernel %#x, ipa %#x, packets in %u out %u", now, m->slave, m->ipa.theirs, m->qrtr.rx_packets,
		    m->qrtr.tx_packets);
	}
	if (!m->ipa.ready) {
		return 0;                       /* wuji_ipa_advance() looks by itself */
	}
	const int err = wuji_ipa_watch();
	if (err) {
		return err;
	}
	const uint32_t loaded = wuji_ipa_loaded();
	if (loaded != m->ipa.loaded) {
		m->ipa.loaded = loaded;
		TELL("uc loaded %u after %u ms", loaded, now);
	}
	if (m->ipa.up && loaded != 1 && !m->ipa.late && now - m->ipa.up_at >= MP_INIT_MS) {
		m->ipa.late = true;             /* told of, no more */
		TELL("uc loaded %u, %u ms after the modem's driver was up", loaded, now - m->ipa.up_at);
	}
	return 0;
}

/* One turn beside service(); never longer than wuji_ipa_advance() takes. 0, or why the modem is to be stopped. */
static int
ipa_turn(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started);
	int err = 0;

	if (m->p2p.in) {
		const int index = qcom_smp2p_find_in(&m->p2p, kIpa);
		const uint32_t theirs = index < 0 ? 0 : qcom_smp2p_in_value(&m->p2p, index);
		if (index >= 0 && !m->ipa.entered) {
			m->ipa.entered = true;
			TELL("modem ipa entry there after %u ms", now);
		}
		if (theirs != m->ipa.theirs) {
			m->ipa.theirs = theirs;
			m->ipa.asked |= theirs & 1;
			STEP("modem ipa entry %#x after %u ms", theirs, now);
		}
	}
	if (m->ready && !(m->slave & MP_READY)) {
		TELL("THE MODEM IS NOT READY ANY MORE after %u ms", now);
		return EIO;
	}
	if (now - m->ipa.looked >= MP_LOOK_MS) {
		m->ipa.looked = now;
		if ((err = ipa_look(m))) {
			return err;
		}
	}
	if (!mp_quiet && !m->cell.leaving) {
		questions_due(m);
	}
	if (m->ipa.ready) {
		err = m->value == 4 ? 0 : m->cell.err ? m->cell.err : ipa_handshake(m);
		return err || m->value < 7 || !m->ipa.complete || m->cell.leaving ? err : cell_trouble(m, cell_turn(m));
	}
	if (m->qrtr.hello_received && now - m->ipa.stepped >= 10) {
		m->ipa.stepped = now;
		err = wuji_ipa_advance(IpaReady, MP_LINE_MS);
		if (err && err != EINPROGRESS) {
			return err;
		}
	} else {
		err = EINPROGRESS;
	}
	if (ms_since(m->started) >= MP_IPA_MS) {
		TELL("THE IPA IS NOT SET UP in %u ms", MP_IPA_MS);
		return ETIMEDOUT;
	}
	if (err) {
		return 0;
	}
	m->ipa.ready = true;
	m->ipa.waits_from = ms_since(m->started);
	m->ipa.loaded = wuji_ipa_loaded();      /* from before: only a change is news */
	TELL("the IPA is set up after %u ms, uc loaded %u so far", ms_since(m->started), m->ipa.loaded);
	/* Announced before the modem's question is answered: it looks for us right after. */
	return m->value == 4 || !qcom_qrtr_add_service(&m->qrtr, IPA_QMI_SERVICE, IPA_QMI_OURS, MP_IPA_PORT, ipa_request, m) ? 0 : ENOSPC;
}

/* ---- =7 and =8: the card, the network, a data session, five pings ----
 * One request at a time to one of six services, all from one port of ours; what each says and what comes next is in WujiCellQmi.h's
 * order. A service that comes back has forgotten us: on again from its first step.
 *
 * In =8 only a modem or an IPA in trouble is an end. No card, a locked one, no network: looked at again. Everything else sets cell.lost: the
 * interface is told, what is left of the session is hung up, and after a pause it goes on with the card, the registration and the first
 * step behind it that is not done. A dial that never had a whole answer, or a session that does not let itself be hung up: no other dial.
 *
 * =8 uses no card but the wanted one. One check stands before every dial, and before a session is the interface's (cell_turn()): 0x47, the wanted
 * card is there and at logical slot 1; then 0x2f, it is ready and its application the primary one. It counts only when nothing but one look at
 * the network comes between; else it is made again. While it does not say yes: no dial, and a session that is there already is hung up.
 * It is made for every look at the network, too, and with a session once a minute, as nobody may tell us of a card that is pulled: then only a no
 * ends the session, not the want of an answer (cell_only_looks()).
 *
 * Before it goes online the modem is told once to put data before voice (CellUse), for as long as it runs. Whatever becomes of that, it goes online.
 *
 * Before a dial on 5G it is told to use 4G alone (Cell4G), as many of them are not answered in time: only once the network lets us dial, for going
 * online brings back what was allowed before within a second. Once the session is the interface's, or that try has failed, what it was allowed before
 * holds again (CellOwn). After a try that failed, or a session of less than a minute, the next one goes the other way. All of that is cell_way()'s.
 * The eSIM has it the other way round, for its session does not outlive the way back (logs/macos-boot/usb-220.txt): it is dialled with all of them,
 * at once, and with 4G alone only behind a dial that has failed. When that session has gone, too, it is all of them again.
 *
 * Beside the steps NAS is asked four more questions at every look at the network (cell_beside()), for the log and for one decision: whether a
 * network that is not our own is one of the card's own country. Its home country is asked right before the look and counts for that look only: the
 * card may be another one by the next.
 *
 * A request counts as sent once GLINK has taken it, and what is noted with it is noted then. Until then the step stands, and is looked at again
 * behind everything that has come in: the word to stop, the modem's words, the generation (cell_ask()).
 *
 * What is known in =8, what ends it, and where it goes on. A new generation (cell_changed()) is a word of the card's service, a service gone or
 * the router's new start. The answer to a request of an older one only settles what was sent: the dial's end and its handle, that the slot or
 * the application was asked for. A step of an older one is not sent any more, but for hanging up; all begins with the slots again.
 *   mapped, checked       a new generation; any request but the look at the network (checked); a new try (mapped)     CellSlots
 *   the step, said        a new generation, but for CellStop                                                         CellSlots
 *   resume                DPM, WDA or WDS gone, the router: CellPort, until the port, the format and the binding are done anew; a session
 *                         that is there is hung up                                                                   CellPort, behind the check
 *   online_at             DMS gone, the router                                                                       CellMode, behind the check
 *   handle                WDS gone; hung up, or ended by the network                                                 the check
 *   dial.out              refused, or a session with a handle; WDS at another port; the router                       the check
 *   dial.number           refused, or a session with a handle; WDS at another port; the next dial                    -
 *   dial.handle           WDS there again: the handle at the same port, nothing at another; ended by the network; the router     CellStop
 *   net                   the next dial                                                                              CellSettings
 *   with_apn, apn_worked, no_apn     a word of the card's service, or it is gone: it may be another card; and refused, or one written: the check
 *   missing, why          registered again; the next check                                                           -
 *   tries                 a session of a minute; a network again, but for one that was gone with Cell4G or less than a minute behind it     -
 *   looks                 a network that lets us dial; the end of the 20 s with 4G alone                             -
 *   card_at               never: chosen once a start                                                                 -
 *   switched, provisioned, switch_error, lowered, again     never: each is asked for once a start, from when it is sent -
 *   there, logical, place, told, card_told, slots_told     the next answer: for the lines and kern.wuji_cell only      -
 *   used                  never: asked for once a start, from when it is sent                                          -
 *   extra, extra_asked    the next look at the network; the home country with the answer it is for                     -
 *   country               the next answer about the network                                                            -
 *   own; only             never, as first said; CellOwn done, beside the steps (cell_gives_back()), or online: true again if 4G alone holds yet     -
 *   way                   the first end of the try, so that it counts once for flip; online; Cell4G does not hold, twice     cell_way()
 *   flip                  the end of the next try (the eSIM's: true only with a dial of WayOwn that failed); a session of a minute, or a minute's wait
 *                         for the network                                                                            cell_way()
 *   net_from              a network that lets us dial; no card; online; the next try; Cell4G does not hold, twice. With Cell4G a refused look begins it, too     -
 *   settled, up_at, look, look_net, open, pinged     the session's: it begins or ends                                -
 *   look_gen              the next look: it tells whether something has happened since that one began                -
 *   unsent                sent, or nothing to send; after MP_SEND_MS, whatever the steps, the modem is stopped       - */

/* What kern.wuji_cell says from here on. */
static void
stage(const struct mp_run *m, unsigned now)
{
	if (m->value == 8) {
		const uint32_t radio = m->cell.radio == 5 || m->cell.radio == 8 || m->cell.radio == 12 ? m->cell.radio : 0;
		const bool runs = now != StageOff && now != StageFailed;
		__atomic_store_n(&mp_state, now | (runs ? (uint32_t)(now == StageWaiting ? m->cell.why : WhyNone) << 4 | radio << 8 |
		    (uint32_t)m->cell.there << 12 | (uint32_t)m->cell.card_at << 14 | (uint32_t)m->cell.place << 16 : 0), __ATOMIC_RELAXED);
	}
}

static void
cell_step(struct mp_run *m, unsigned step, uint32_t pause_ms)
{
	const uint32_t now = ms_since(m->started);
	m->cell.step = step;
	m->cell.step_gen = m->cell.gen;
	m->cell.waiting = m->cell.said = false;
	m->cell.since = now;
	m->cell.due = now + pause_ms;
}

/* The look at the card that comes once a minute with a session, and nothing has happened since it began: only a no counts. */
static bool
cell_only_looks(const struct mp_run *m)
{
	return m->cell.up_at && m->cell.step < CellMode && m->cell.look_gen == m->cell.gen;
}

/* What went wrong: an end, or with cell.stays another beginning. */
static int
cell_trouble(struct mp_run *m, int err)
{
	if (!err || !m->cell.stays) {
		return err;
	}
	if (cell_only_looks(m)) {
		cell_step(m, CellPing, 0);
		return 0;
	}
	if (m->cell.switch_error && m->cell.switch_error != (int)CELL_NO_EFFECT) {
		TELL("cell: SLOT 2 WAS REFUSED: no session until the next start");
		m->cell.held = true;
		m->cell.waiting = false;                /* nor waited for */
		m->cell.why = WhySlot;
	} else if (!m->cell.lost) {
		m->cell.lost = err == EPERM ? kRoaming : cell_asks[m->cell.step].name;
	}
	return 0;
}

/* What is done once is told of, however late, and what was told quietly is on the disk before it. */
static void
cell_aloud(void)
{
	mp_quiet = false;
	LAND();
}

/* The card that is used is the eSIM; not while none is chosen. */
static bool
cell_esim(const struct mp_run *m)
{
	return m->cell.card_at == CellWant2;
}

/* How long until the next one of what is counted there. */
static uint32_t
cell_pause(unsigned *count)
{
	static const uint8_t seconds[] __attribute__((section("__DATA_CONST,__const"))) = {5, 10, 30, 60};
	const unsigned n = MIN(*count, 3u);
	*count += 1;
	return seconds[n] * 1000u;
}

/* The session is over, for the interface too: a packet that is still on its way is refused. */
static uint32_t
cell_over(struct mp_run *m)
{
	const uint32_t lasted = m->cell.up_at ? ms_since(m->started) - m->cell.up_at : 0;
	m->cell.flip &= lasted < MP_CELL_LONG_MS;
	if (m->cell.up_at) {
		NET(wuji_cell_session, NULL);
		m->cell.up_at = 0;
	}
	return lasted;
}

static bool
cell_mapped(const struct mp_run *m)
{
	return m->cell.mapped == m->cell.gen;
}

/* Where the way to the card begins: where the slots are is asked first when it is not known, but for a card that is not chosen yet. */
static unsigned
cell_first(const struct mp_run *m)
{
	return !cell_mapped(m) && m->cell.card_at ? CellSlots : CellCard;
}

/* =8: another generation: a service or the router is gone, or the card's service has a word. card: it is about the card, and that may be another
 * one now, with an APN of its own. =7 has one generation: only where the slots are is asked again, once a card has been chosen. */
static void
cell_changed(struct mp_run *m, bool card)
{
	if (!m->cell.stays) {
		m->cell.mapped = card && m->cell.card_at ? 0 : m->cell.mapped;
		return;
	}
	m->cell.gen++;
	if (card) {
		if (m->cell.no_apn) {
			m->cell.due = ms_since(m->started) + cell_pause(&m->cell.tries);
		}
		m->cell.with_apn = m->cell.apn_worked = m->cell.no_apn = false;
		m->cell.country = 0;            /* it stood in for the last card's */
	}
}

/* The way to the card, and with it to a dial. In =8 all of it, whatever was said before. */
static void
cell_again(struct mp_run *m, uint32_t pause_ms)
{
	if (m->cell.stays) {
		const uint32_t waits = ms_since(m->started) - m->cell.net_from;
		if (m->cell.way < Way4G && m->cell.flip && m->cell.net_from && waits < MP_CELL_LAST_MS) {
			pause_ms = MIN(pause_ms, MP_CELL_LAST_MS - waits);
		}
		m->cell.mapped = 0;
	}
	cell_step(m, cell_first(m), pause_ms);
}

/* The card does not do now: looked at again later. A session that waits for this look only is hung up first. */
static void
cell_card_later(struct mp_run *m, uint8_t why, uint32_t pause_ms)
{
	m->cell.why = why;
	if (m->cell.handle) {
		m->cell.lost = kOtherCard;
	} else {
		cell_again(m, pause_ms);
	}
}

/* cell.lost: the one line of it, and the next try. */
static void
cell_redial(struct mp_run *m)
{
	const bool up = m->cell.up_at != 0;
	const uint32_t lasted = cell_over(m), dialled = m->cell.dial.at ? ms_since(m->started) - m->cell.dial.at : 0;

	mp_quiet = true;
	m->cell.pinged = m->cell.settled && m->cell.lost != kNoWay;
	m->cell.why = m->cell.lost == kOtherCard || m->cell.lost == kNo4G ? m->cell.why : m->cell.lost == kRoaming ? WhyRoaming :
	    m->cell.step >= CellPort ? WhyNoDial : m->cell.step > CellProvision ? WhyNoSignal : m->cell.step == CellCard ? WhyNoCard : WhySlot;
	m->cell.tries = lasted >= MP_CELL_LONG_MS ? 0 : m->cell.tries;
	m->cell.looks = m->cell.lost == kNo4G ? 0 : m->cell.looks;      /* with the other radios it is another look, and no failure */
	m->cell.pause = cell_pause(m->cell.lost == kNo4G ? &m->cell.looks : &m->cell.tries);
	if (m->cell.way != WayOpen) {           /* else it has counted */
		m->cell.flip = cell_esim(m) ? m->cell.way == WayOwn && m->cell.lost == cell_asks[CellStart].name :
		    m->cell.way >= Way4G && lasted < MP_CELL_LONG_MS;
	}
	m->cell.way = m->cell.dial.at = m->cell.net_from = 0;
	if (up) {
		WUJI_LOG("mpss: cell: THE SESSION IS OVER after %u s: %s (call end reason %u, type %u, reason %u; 4G %d dBm, 5G %d dBm at the last look; "
		    "0: not told); again in %u s\n", lasted / 1000, m->cell.lost, m->cell.end.reason, m->cell.end.type, m->cell.end.detail,
		    m->cell.extra.signal[0][0], m->cell.extra.signal[1][0], m->cell.pause / 1000);
	} else {
		WUJI_LOG("mpss: cell: NO SESSION: %s (error %d, call end reason %u, type %u, reason %u, %u ms behind the dial; 0: none); again in %u s\n",
		    m->cell.lost, m->cell.refusal, m->cell.end.reason, m->cell.end.type, m->cell.end.detail, dialled, m->cell.pause / 1000);
	}
	m->cell.lost = NULL;
	m->cell.open = false;
	m->cell.refusal = 0;
	m->cell.end = (struct cell_end){0, 0, 0};
	m->cell.redials++;
	if (m->cell.handle) {                   /* the modem still has it: hung up first; asked again after a pause */
		cell_step(m, CellStop, m->cell.step == CellStop ? m->cell.pause : 0);
	} else {
		cell_again(m, m->cell.pause);
	}
}

/* What an earlier step has agreed on is gone: back to it, and nothing behind the registration counts any more. With a session there is no way
 * back, nor in =8 after its first one, but while it is parked: then only ipa_forget() comes here. */
static void
cell_back(struct mp_run *m, unsigned step)
{
	if ((m->cell.settled || m->cell.handle) && !(m->cell.leaving && park_on())) {
		m->cell.err = ENETDOWN;
	} else if (step == CellCard) {
		cell_changed(m, true);
		m->cell.resume = CellPort;
		m->cell.began = m->cell.stays;          /* =7: the card gets its time again */
		m->cell.online_at = 0;
		if (m->cell.stays) {
			cell_aloud();                   /* the IPA is told all of it once more */
		}
		cell_again(m, 0);
	} else if (step <= m->cell.step) {
		cell_step(m, step, 0);
	}
}

static void
cell_service_moved(struct mp_run *m, uint32_t type, const uint32_t w[4])
{
	for (unsigned s = 0; s < CellServices; s++) {
		const bool same = m->cell.at[s].node == w[2] && m->cell.at[s].port == w[3], gone = type == QCOM_QRTR_DEL_SERVER;
		if (cell_services[s].number != w[0] || (m->cell.at[s].port ? gone != same || (!gone && m->cell.at[s].instance != w[1]) : gone)) {
			continue;               /* another one of its kind: the first is ours */
		}
		if (m->cell.at[s].port) {
			cell_changed(m, s == CellUim);
		}
		if (m->cell.at[s].port && m->cell.stays) {      /* what is not done yet is not done: cell_turn() begins again */
			m->cell.resume = cell_services[s].first >= CellPort ? CellPort : m->cell.resume;
			m->cell.online_at = s == CellDms ? 0 : m->cell.online_at;
			m->cell.waiting &= cell_asks[m->cell.asking].service != s;      /* nobody answers that any more */
			if (s == CellWds && !m->cell.lost && (m->cell.handle || (m->cell.dial.out && m->cell.dial.at))) {
				m->cell.lost = kServiceGone;
			}
		} else if (m->cell.at[s].port && (m->cell.step < CellSettings || s == CellWds)) {
			TELL("cell: service %u has gone", w[0]);
			cell_back(m, cell_services[s].first);
		}
		if (s == CellWds) {
			const bool there = w[2] == m->cell.dial.node && w[3] == m->cell.dial.port;      /* where it was dialled */
			m->cell.handle = there ? m->cell.dial.handle : 0;       /* else it went with it */
			m->cell.dial.handle = 0;
			if (!gone && !there) {          /* and so did the dial: whatever comes from there yet is nobody's */
				m->cell.dial.out = false;
				m->cell.dial.number = 0;
			}
		}
		m->cell.at[s].node = w[2];
		m->cell.at[s].port = gone ? 0 : w[3];
		m->cell.at[s].instance = w[1];
	}
}

/* With NAS, beside the steps: not kept while GLINK is busy, not waited for, and read when it is answered (cell_beside_told()). */
static void
cell_beside(struct mp_run *m, unsigned what)
{
	uint8_t ask[QCOM_QMI_HEADER];

	m->cell.extra_asked[what] = 0;
	queue_send(m);          /* what only waits for its turn does not keep GLINK busy */
	if (!m->cell.at[CellNas].port || m->q_count) {
		return;
	}
	m->cell.extra_number = m->cell.extra_number == 0xffff ? 1 : m->cell.extra_number + 1;
	ipa_put_header(ask, QCOM_QMI_REQUEST, m->cell.extra_number, cell_extras[what], 0);
	if (qcom_qrtr_send_data(&m->qrtr, MP_EXTRA_PORT, m->cell.at[CellNas].node, m->cell.at[CellNas].port, ask, sizeof(ask))) {
		return;
	}
	queue_send(m);
	if (m->q_count) {
		queue_pop(m);
	} else {
		m->cell.extra_asked[what] = m->cell.extra_number;
	}
}

/* The first MP_CELL_WATCH_MS online. */
static bool
cell_watched(const struct mp_run *m)
{
	return m->cell.online_at && ms_since(m->started) - m->cell.online_at < MP_CELL_WATCH_MS;
}

/* What the modem says to CellUse, once. */
static void
cell_use_told(struct mp_run *m)
{
	if (m->cell.used == UseAsked) {         /* NAS went before it answered: what is known is from before */
		m->cell.used_before = m->cell.extra.use;
		m->cell.extra.use = 0;
	}
	if (m->cell.used == UseAsked || m->cell.used == UseOver) {
		m->cell.used = UseTold;
		TELL("cell: who comes first: %u before, %u now (1 voice, 2 data, 0: not told)%s", m->cell.used_before, m->cell.extra.use,
		    m->cell.extra.use == 1 ? kNotData : kEmpty);
	}
}

/* The network lets us dial: how, settled at each such look and nowhere else. On 5G with 4G alone, asked for first; the other way with what the modem is
 * allowed, on 5G not before MP_CELL_OWN_MS. The eSIM goes the other way first, and never waits for that. */
static void
cell_way(struct mp_run *m)
{
	const bool wide = m->cell.way < Way4G && m->cell.radio == 12, esim = cell_esim(m);
	if (wide && m->cell.flip == esim && (m->cell.own & 0x50) == 0x50) {    /* 4G and 5G both; =7 is not told */
		cell_step(m, Cell4G, 0);
	} else if (wide && m->cell.flip && !esim && ms_since(m->started) - m->cell.online_at < MP_CELL_OWN_MS) {
		cell_again(m, MP_CELL_LOOK_MS);
	} else {
		m->cell.way = MAX(m->cell.way, WayOwn);
		cell_step(m, m->cell.stays ? m->cell.resume : CellPort, m->cell.way >= Way4G && m->cell.extra_asked[CellExtraUse] ? MP_CELL_TOLD_MS : 0);
	}
}

/* What is allowed is told, right behind a look: 4G alone that does not hold is asked for once more, and then it goes the other way, which is no
 * failure. Nobody dials then, though it may be on 4G yet. And 4G alone that holds where nothing is owed any more: neither going online has ended it,
 * nor the way back a minute ago. That is owed again. */
static void
cell_4g_holds(struct mp_run *m)
{
	const unsigned allowed = m->cell.extra.allowed;
	const uint32_t now = ms_since(m->started), online = m->cell.online_at ? now - m->cell.online_at : 0;
	if (allowed == 0x10 && !m->cell.only && (m->cell.own & 0x50) == 0x50 && now >= m->cell.own_due && online >= 2 * MP_CELL_LOOK_MS) {
		TELL("cell: 4G ALONE YET, %u ms after online: %#x is asked for", online, m->cell.own);
		m->cell.only = true;
		m->cell.widened = false;
	}
	if (m->cell.way < Way4G || m->cell.asking != CellServing || !m->cell.online_at || m->cell.handle || m->cell.lost || m->cell.leaving ||
	    m->cell.step_gen != m->cell.gen || !allowed || allowed == 0x10) {
		return;
	}
	TELL("cell: 4G ALONE DOES NOT HOLD: allowed %#x, asked for %u times", allowed, m->cell.way - Way4G + 1u);
	if (m->cell.way == Way4G) {
		cell_step(m, Cell4G, 0);
	} else {
		m->cell.flip = !cell_esim(m);
		m->cell.way = m->cell.net_from = 0;
		cell_again(m, 0);
	}
}

/* CellUse is over, whatever became of it: online all the same, and it is not asked again. */
static int
cell_used(struct mp_run *m)
{
	m->cell.refusal = 0;
	m->cell.used = UseOver;
	m->cell.used_before = m->cell.extra.use;
	m->cell.extra.use = 0;
	cell_beside(m, CellExtraUse);
	if (m->cell.step_gen == m->cell.gen) {
		cell_step(m, CellOnline, 0);
	} else {
		cell_again(m, 0);               /* something has happened while it was waited for: the card first */
	}
	return 0;
}

/* What the modem says to Cell4G or CellOwn; -1: nothing. It goes on whatever becomes of the first, and only a yes settles the other one. */
static void
cell_rats_told(struct mp_run *m, int error)
{
	const bool own = m->cell.asking == CellOwn;
	TELL("cell: %s: error %d (0: done, -1: not told); before it was %#x", cell_asks[m->cell.asking].name, error, m->cell.own);
	if (own && (!error || error == (int)CELL_NO_EFFECT)) {
		m->cell.only = false;
		m->cell.widened = true;
	} else if (!own) {
		cell_again(m, MP_CELL_LOOK_MS);         /* for a few ms it is said to be as before */
	}
}

/* The line of a look at the network, when all of it is answered, or with what there is when the next look begins (over). For the first
 * MP_CELL_WATCH_MS each has one, then only one that says something new but for the signal. */
static void
cell_looked(struct mp_run *m, bool over)
{
	const struct cell_extra *x = &m->cell.extra;
	const uint16_t *asked = m->cell.extra_asked;
	if (!m->cell.look_open || (!over && (asked[CellExtraSystem] || asked[CellExtraSignal] || asked[CellExtraUse]))) {
		return;
	}
	m->cell.look_open = false;
	const uint64_t told = (uint64_t)x->allowed << 48 | (uint64_t)x->off << 32 | (uint32_t)x->refused[1] << 24 | (uint32_t)x->refused[0] << 16 |
	    (uint32_t)m->cell.radio << 8 | (x->use & 15u) << 4 | m->cell.place;
	if (told == m->cell.look_told && !cell_watched(m)) {
		return;
	}
	m->cell.look_told = told;
	TELL("cell: look: %s, radio %u; 4G %d %d %d, 5G %d %d %d (dBm, dB, 0.1 dB); refused by 4G %u, 5G %u (3GPP's cause); switched off %#x, allowed %#x; "
	    "%u first (1 voice, 2 data); answered %#x of 0xf; 0: not told", kPlaces[m->cell.place], m->cell.radio, x->signal[0][0], x->signal[0][1],
	    x->signal[0][2], x->signal[1][0], x->signal[1][1], x->signal[1][2], x->refused[0], x->refused[1], x->off, x->allowed, x->use,
	    x->told);
}

/* An answer to one of them. */
static void
cell_beside_told(struct mp_run *m, uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	QcomQmiMessage msg;
	if (qcom_qmi_parse(data, length, &msg) || msg.type != QCOM_QMI_RESPONSE || node != m->cell.at[CellNas].node ||
	    port != m->cell.at[CellNas].port) {
		return;
	}
	for (unsigned what = 0; what < CellExtras; what++) {
		if (!m->cell.extra_asked[what] || m->cell.extra_asked[what] != msg.transaction || cell_extras[what] != msg.message) {
			continue;
		}
		m->cell.extra_asked[what] = 0;
		if (!cell_result(&msg)) {
			cell_extra_read(&m->cell.extra, what, &msg);
		}
		m->cell.own = m->cell.own ? m->cell.own : m->cell.extra.allowed;        /* while it is 0 nothing was changed */
		if (what == CellExtraUse && m->cell.used == UseOver) {
			cell_use_told(m);
		}
		cell_looked(m, false);
		if (what == CellExtraUse) {
			cell_4g_holds(m);
		}
	}
}

/* "next:", on the disk before it is done. true: =8 has waited for that, and looks first at what has come in meanwhile. */
static bool
cell_next(struct mp_run *m, const char *what)
{
	if (mp_quiet || m->cell.said) {
		m->cell.said = false;
		return false;
	}
	NEXT("cell: %s", what);
	return m->cell.said = m->cell.stays && !m->cell.leaving;
}

/* In =8 a request is sent once GLINK has taken it, behind whatever waits already. Until then it is not kept, and nothing is noted: cell_turn() asks
 * again if the step still holds behind what has come in meanwhile. */
static int
cell_ask(struct mp_run *m, unsigned ask)
{
	const unsigned s = cell_asks[ask].service;
	const uint16_t number = m->cell.number == 0xffff ? 1 : m->cell.number + 1;
	uint8_t packet[QCOM_QRTR_HEADER + CELL_REQUEST_BYTES + 3], more[CELL_MORE_BYTES];
	uint32_t bytes = 0;

	if (cell_asks[ask].changes && cell_next(m, cell_asks[ask].name)) {
		return 0;
	}
	/* What is asked besides is asked once, not again with a request that GLINK did not take: that would keep GLINK busy. */
	if (ask == CellServing && m->cell.stays && !m->cell.said) {
		cell_use_told(m);
		cell_looked(m, true);
		memset(&m->cell.extra, 0, sizeof(m->cell.extra));
		memset(m->cell.extra_asked, 0, sizeof(m->cell.extra_asked));
		cell_beside(m, CellExtraHome);
	} else if (ask == CellUse && !m->cell.unsent) {
		cell_beside(m, CellExtraUse);
	}
	if (ask == CellProvision) {
		bytes = cell_put_aid(more, &m->cell.card);
	} else if (ask == CellStart && m->cell.with_apn) {
		bytes = cell_put_apn(more, m->cell.apn);
	} else if (ask == CellStop) {
		ipa_put32(ipa_put_tlv(more, 1, 4), m->cell.handle);
		bytes = 7;
	} else if (ask == CellOwn) {
		_Static_assert(sizeof((uint8_t[]){CELL_RATS_BODY}) + sizeof(m->cell.own) == 9, "0x33: for this start only, the radios of before, nothing else");
		memcpy(more, &m->cell.own, bytes = sizeof(m->cell.own));
	}
	const uint32_t n = cell_request(packet + QCOM_QRTR_HEADER, ask, number, more, bytes);
	if (m->cell.stays) {
		queue_send(m);
	}
	bool sent = (!m->cell.stays || !m->q_count) && !qcom_qrtr_send_packet(&m->qrtr, MP_CELL_PORT, m->cell.at[s].node, m->cell.at[s].port, packet, n);
	wipe(packet, sizeof(packet));           /* the card's application or an APN */
	wipe(more, sizeof(more));
	if (m->cell.stays) {
		queue_send(m);
		if (sent && m->q_count) {
			queue_pop(m);
			sent = false;
		}
		m->cell.said = !sent;
		m->cell.unsent = sent ? 0 : m->cell.unsent ? m->cell.unsent : ms_since(m->started);
		if (!sent) {
			return 0;
		}
	}
	m->cell.provisioned |= ask == CellProvision;
	if (ask == CellSlot) {
		m->cell.switched = true;
		m->cell.card_at = 2;
	}
	if (ask == CellUse) {
		m->cell.used = UseAsked;
	}
	m->cell.touched |= ask == CellOnline;
	m->cell.lowered |= ask == CellLow && !m->cell.leaving;
	m->cell.again |= ask == CellRegister;
	m->cell.checked = ask == CellServing ? m->cell.checked : 0;
	m->cell.number = number;
	m->cell.asking = ask;
	m->cell.asked_at = ms_since(m->started);
	m->cell.waiting = sent;
	if (ask == CellStart && m->cell.stays) {
		WUJI_LOG("mpss: cell: DIALLED: radio %u, %u ms after online\n", m->cell.radio, m->cell.asked_at - m->cell.online_at);
	}
	if (ask == Cell4G) {
		m->cell.way = m->cell.way == Way4G ? Way4GAgain : Way4G;
		m->cell.only = true;
		m->cell.net_from = m->cell.asked_at;
		m->cell.due = m->cell.asked_at + MP_CELL_LOOK_MS;       /* the same if NAS goes, and nobody answers */
	}
	m->cell.own_due = ask == Cell4G ? 0 : ask == CellOwn ? m->cell.asked_at + MP_CELL_LONG_MS : m->cell.own_due;
	if (ask == CellStart) {
		memset(&m->cell.net, 0, sizeof(m->cell.net));
		m->cell.dial.at = m->cell.stays ? m->cell.asked_at : 0;
		m->cell.dial.node = m->cell.at[s].node;
		m->cell.dial.port = m->cell.at[s].port;
		m->cell.dial.number = number;
		m->cell.dial.out = sent;
		m->cell.end = (struct cell_end){0, 0, 0};       /* that of a dial refused for its APN */
	}
	if (ask == CellServing && m->cell.stays) {      /* behind it: it is the one that is waited for */
		for (unsigned what = CellExtraHome + 1; what < CellExtras; what++) {
			cell_beside(m, what);
		}
	}
	return m->cell.waiting ? 0 : EIO;
}

/* Between two looks at the card. */
static uint32_t
cell_card_pause(const struct mp_run *m)
{
	const bool calm = m->cell.settled || (m->cell.stays && ms_since(m->started) - m->cell.card_from >= MP_CELL_CARD_MS);
	return calm ? MP_CELL_CALM_MS : MP_CELL_LOOK_MS;
}

/* The card's status: what now? */
static int
cell_card_told(struct mp_run *m, const QcomQmiMessage *msg)
{
	struct cell_card *c = &m->cell.card;
	uint32_t size = 0;
	const uint8_t *v = qcom_qmi_tlv(msg, 0x10, &size);
	if (!cell_card_read(v, size, c)) {
		TELL("cell: the card's status: an answer we cannot read");
		return EIO;
	}
	const uint32_t told = 1u << 31 | (c->primary & 15u) << 20 | (c->primary_slot & 15u) << 16 | (c->slot[0].card & 15u) << 12 |
	    (c->slot[1].card & 15u) << 8 | (c->slot[0].app & 15u) << 4 | (c->slot[1].app & 15u);
	const bool news = told != m->cell.card_told;
	if (news) {
		m->cell.card_told = told;
		TELL("cell: slot 1: card %u, application %u; slot 2: card %u, application %u (255: none); the primary one: slot %u, number %u "
		    "(from 0, 255: none), ours %d", c->slot[0].card, c->slot[0].app, c->slot[1].card, c->slot[1].app, c->primary_slot, c->primary,
		    cell_card_primary(c));
	}
	if (cell_only_looks(m) && (!v[8] || (c->slot[0].card == 1 && (!c->slot[0].app || c->slot[0].app == CELL_NO_APP)))) {
		return EIO;                             /* 0x47 has just said that it is there, and this does not say how it is */
	}
	if (!m->cell.slots_told && m->cell.switched && c->slot[1].card == 1) {
		m->cell.mapped = 0;                     /* =7 took it for granted, and there are two after all: which one is it? */
	}
	const int next = cell_card_next(c, m->cell.card_at ? m->cell.card_at : CellWantAny, cell_mapped(m), m->cell.switched, m->cell.provisioned);
	if (m->cell.stays && !m->cell.card_at && (next >= 0 || (c->slot[0].card == 1 && c->slot[1].card == 1))) {
		cell_step(m, CellSlots, 0);             /* CellWantAny: there is one to choose, and CellSlots says which */
		return 0;
	}
	if (next == CardStop) {
		if (news) {
			TELL("cell: THE CARD IS LOCKED: application state 2 wants a PIN, 3 a PUK, 4 the operator's code, 5 is blocked, 6 is illegal. "
			    "Nothing is sent to it");
		}
		if (!m->cell.stays) {
			return EACCES;
		}
		cell_card_later(m, WhyLocked, MP_CELL_LONG_MS);
		return 0;
	}
	if (next == CardWait) {
		cell_card_later(m, WhyNoCard, cell_card_pause(m));
		return 0;
	}
	m->cell.why = m->cell.online_at && m->cell.why > WhyLocked ? m->cell.why : WhyNone;
	if (!m->cell.online_at) {
		cell_aloud();
	}
	if (next == CellMode) {
		m->cell.card_at = m->cell.card_at ? m->cell.card_at : 1;
		m->cell.checked = m->cell.gen;
		cell_step(m, m->cell.handle ? (m->cell.net.address ? CellPing : CellSettings) : !m->cell.stays || !m->cell.online_at ? CellMode :
		    CellServing, 0);
	} else {
		cell_step(m, (unsigned)next, 0);
	}
	return 0;
}

/* Where the physical slots are. The card that is used is not at logical slot 1: slot 2's is asked for once, and then looked at again until the
 * card's time is over. CellWantAny in =8: the tray's card if there is one, whether the modem uses its slot or not; the eSIM only once the tray is
 * said to be empty. What is not said is waited for. */
static int
cell_slots_told(struct mp_run *m, const QcomQmiMessage *msg)
{
	struct cell_slots s;
	if (!cell_slots_read(msg, &s)) {
		TELL("cell: the slots' status: an answer we cannot read");
		return EIO;
	}
	const uint32_t told = 1u << 30 | (s.at[0].card & 15u) << 20 | (s.at[1].card & 15u) << 16 | (s.at[0].state & 15u) << 12 |
	    (s.at[1].state & 15u) << 8 | (s.at[0].logical & 15u) << 4 | (s.at[1].logical & 15u);
	if (told != m->cell.slots_told) {
		m->cell.slots_told = told;
		TELL("cell: physical slot 1: card %u, state %u, logical slot %u; 2: card %u, state %u, logical slot %u (card 2: there, state 1: active)",
		    s.at[0].card, s.at[0].state, s.at[0].logical, s.at[1].card, s.at[1].state, s.at[1].logical);
	}
	m->cell.logical[0] = s.at[0].logical;
	m->cell.logical[1] = s.at[1].logical;
	m->cell.there = (uint8_t)((s.at[0].card == 2) | (s.at[1].card == 2) << 1);
	if (m->cell.switch_error && m->cell.switch_error != (int)CELL_NO_EFFECT) {
		return EIO;                             /* slot 2 was refused: this look was for the line above only */
	}
	const unsigned first = cell_slots_first(&s);
	if (!m->cell.card_at) {
		const bool tray = s.at[0].card == 2, alone = s.at[0].card == 1 && s.at[1].card == 2;
		if (!tray && !alone) {
			cell_card_later(m, WhyNoCard, cell_card_pause(m));
			return 0;
		}
		m->cell.why = WhyNone;
		if (alone && first != 2) {
			cell_aloud();
			cell_step(m, CellSlot, 0);
			return 0;
		}
		m->cell.card_at = tray ? 1 : 2;         /* for good */
	}
	const unsigned at = m->cell.card_at;
	const bool there = s.at[at - 1].card == 2;
	m->cell.net_from = s.at[at - 1].card == 1 ? 0 : m->cell.net_from;       /* without a card no network is waited for */
	if (cell_only_looks(m) && !s.at[at - 1].card) {
		return EIO;                             /* it is not said */
	}
	if (first == at && there) {
		m->cell.mapped = m->cell.gen;
		cell_step(m, CellCard, 0);
	} else if (at == 2 && !m->cell.switched && !m->cell.handle) {
		cell_step(m, CellCard, 0);              /* can it be asked for already? */
	} else {
		cell_card_later(m, there ? WhySlot : WhyNoCard, cell_card_pause(m));
	}
	return 0;
}

/* The network once more after a pause; in =8 with all that comes before it: the card may be pulled and put back meanwhile, without a word. */
static void
cell_later(struct mp_run *m, uint32_t pause_ms)
{
	if (m->cell.stays) {
		cell_again(m, pause_ms);
	} else {
		m->cell.due = ms_since(m->started) + pause_ms;
	}
}

/* 4G alone has not brought a network in time: over, wherever the steps are, and an answer that comes with the end of it is late. */
static bool
cell_4g_over(struct mp_run *m)
{
	const bool over = m->cell.way >= Way4G && m->cell.online_at && m->cell.net_from && ms_since(m->started) - m->cell.net_from >= MP_CELL_4G_MS;
	m->cell.lost = over && !m->cell.lost ? kNo4G : m->cell.lost;
	return over;
}

static int
cell_serving_told(struct mp_run *m, const QcomQmiMessage *msg)
{
	struct cell_serving s = {0, 0, 0, 0, 0};
	if (!cell_serving_read(msg, &s)) {
		STEP("cell: the serving system: an answer we cannot read");
		return m->cell.up_at ? 0 : EIO;
	}
	const uint32_t told = (uint32_t)s.registration << 24 | (uint32_t)s.attached << 16 | (uint32_t)s.roaming << 8 | s.radio;
	const bool news = ((told ^ m->cell.told) & (mp_quiet ? 0xff00ffffu : ~0u)) != 0, ends = m->value == 7;
	m->cell.radio = s.radio;
	/* While a session is up, the country it was made in stands in for a home country that is not told. */
	m->cell.place = (uint8_t)cell_place(&s, m->cell.extra.country || !m->cell.up_at ? m->cell.extra.country : m->cell.country);
	const bool ours = m->cell.place == CellAtHome || m->cell.place == CellDomestic;
	m->cell.country = ours ? s.country : 0;
	if (news) {
		m->cell.told = told;
		TELL("cell: registration %u (1 yes, 3 denied), packet domain %u (1 attached), roaming %u (0 roaming, 1 at home, 255 not told), "
		    "radio %u, %u ms after online", s.registration, s.attached, s.roaming, s.radio, ms_since(m->started) - m->cell.online_at);
	}
	m->cell.look_open = m->cell.stays;
	cell_looked(m, false);
	/* The eSIM, just behind Cell4G, which its flip does not tell (that is true only behind a dial with own): 5G was not seen since, nor is it a minute */
	const bool behind = cell_esim(m) && m->cell.widened &&
	    (!m->cell.net_from || ms_since(m->started) - m->cell.net_from <= MP_CELL_LONG_MS);
	if (m->cell.widened && s.registration == 1 && s.attached == 1 && s.radio == 12) {
		m->cell.widened = false;
		TELL("cell: BACK ON 5G");
	}
	const bool denied = s.registration == 3, roams = m->cell.place >= CellAbroad;
	if (denied && (ends || news)) {
		TELL("cell: THE NETWORK HAS DENIED US");
	}
	if (roams && (ends || news)) {
		TELL("cell: ROAMING: no session");
	}
	if (m->cell.up_at) {                    /* =8, at every look: a session does not go abroad */
		return roams ? EPERM : 0;
	}
	if (ends && (denied || roams)) {
		return denied ? EACCES : EPERM;
	}
	const uint32_t now = ms_since(m->started);
	m->cell.missing = s.registration == 1 || denied ? 0 : m->cell.missing ? m->cell.missing : now;
	const bool goes = s.attached == 1 && ours && (m->cell.way < Way4G || (s.radio == 8 && !cell_4g_over(m)));
	m->cell.flip &= !goes || !m->cell.net_from || now - m->cell.net_from <= MP_CELL_LONG_MS;        /* else it was the signal, not 4G alone */
	m->cell.net_from = goes ? 0 : m->cell.net_from ? m->cell.net_from : now;
	if (goes) {
		park_mark(m, ParkReg);
		m->cell.looks = 0;
		if (m->cell.why >= WhyNoSignal && m->cell.why <= WhyRoaming) {
			m->cell.why = WhyNone;          /* and with Cell4G, or just behind it, that alone may have kept the network away */
			m->cell.tries = m->cell.way < Way4G && !m->cell.flip && !behind ? 0 : m->cell.tries;
		}
		mp_quiet &= m->cell.settled || m->cell.redials > 2;     /* the first tries to dial are told of in full, however late */
		cell_way(m);
	} else if (!m->cell.stays || (!m->cell.settled && m->cell.missing && now - m->cell.missing < MP_CELL_REGISTER_MS)) {
		m->cell.why = WhyNoSignal;
		cell_later(m, MP_CELL_LOOK_MS);
	} else {
		m->cell.why = denied ? WhyDenied : roams ? WhyRoaming : WhyNoSignal;
		cell_later(m, m->cell.way >= Way4G ? MP_CELL_LOOK_MS : m->cell.looks++ < MP_CELL_SEEKS ? MP_CELL_SEEK_MS :
		    MP_CELL_LONG_MS);                                   /* the modem is asked, not the network */
	}
	return 0;
}

/* =8, the modem's own profile was refused for its APN: once more with the one that was written by hand, else with `home`, the home network's.
 * With neither it waits for one to be written. */
static void
cell_with_apn(struct mp_run *m, const char *home)
{
	lck_mtx_lock(&mp_lock);
	const bool given = mp_apn[0] != 0;
	strlcpy(m->cell.apn, given ? mp_apn : home, sizeof(m->cell.apn));
	m->cell.apn_seen = __atomic_load_n(&mp_apn_set, __ATOMIC_RELAXED);
	lck_mtx_unlock(&mp_lock);
	if (!m->cell.apn[0]) {
		TELL("cell: REFUSED FOR ITS APN, and there is no other: kern.wuji_cell_apn takes one");
		m->cell.no_apn = true;
		m->cell.why = WhyApn;
		return;
	}
	m->cell.with_apn = true;
	TELL("cell: once more, with %s APN instead of the default profile", given ? kGivenApn : kHomeApn);
	cell_again(m, 0);
}

/* Behind CellMode. */
static unsigned
cell_to_online(struct mp_run *m)
{
	if (!m->cell.stays || m->cell.used != UseNot) {
		return CellOnline;
	}
	if (m->cell.data_first) {
		return CellUse;
	}
	m->cell.used = UseTold;
	TELL("cell: kern.wuji_cell_data is 0: who comes first stays as it is");
	return CellOnline;
}

/* The request was refused with a QMI error, or answered without a result (-1). */
static int
cell_refused(struct mp_run *m, const QcomQmiMessage *msg, int error)
{
	const unsigned ask = m->cell.asking;
	const uint32_t now = ms_since(m->started);

	if (ask == CellCard || ask == CellServing) {
		if (m->cell.told != (uint32_t)error) {
			m->cell.told = (uint32_t)error;
			STEP("cell: %s: error %d", cell_asks[ask].name, error);
		}
		if (cell_only_looks(m)) {
			return EIO;
		}
		if (ask == CellCard && m->cell.stays) { /* from the slots on */
			cell_card_later(m, m->cell.why, cell_pause(&m->cell.looks));
		} else if (!m->cell.up_at) {            /* asked again until its time is over */
			m->cell.net_from = m->cell.way < Way4G || m->cell.net_from ? m->cell.net_from : now;  /* 4G alone has no longer for that */
			cell_later(m, m->cell.stays ? cell_pause(&m->cell.looks) : MP_CELL_LOOK_MS);
		}
		return 0;
	}
	m->cell.refusal = error;
	STEP("cell: %s: REFUSED, error %d, after %u ms", cell_asks[ask].name, error, now - m->cell.asked_at);
	if (ask == CellMode) {
		cell_step(m, cell_to_online(m), 0);     /* only told of */
		return 0;
	}
	if (ask == CellUse) {
		return cell_used(m);
	}
	if (ask == CellSlot && error < 0 && m->cell.stays) {    /* it may have been done: the slots are looked at, it is not asked for again */
		cell_again(m, MP_CELL_LOOK_MS);
		return 0;
	}
	if (ask == CellSlot && m->cell.want != CellWantAny) {   /* for the line of where they are: it goes no further */
		cell_step(m, CellSlots, 0);
		return 0;
	}
	if (ask == CellHome) {
		cell_with_apn(m, kEmpty);
		return 0;
	}
	if (ask == CellProvision) {                     /* it may be the primary one all the same; if not, the card's time runs out */
		cell_step(m, CellCard, MP_CELL_LOOK_MS);
		return 0;
	}
	if (ask == CellOnline && error == (int)CELL_NOT_READY && !m->cell.lowered) {
		cell_step(m, CellLow, 0);
		return 0;
	}
	if (ask == CellStart) {
		const struct cell_end end = m->cell.end = cell_end_read(msg);
		STEP("cell: call end reason %u, type %u, reason %u (0: not told)", end.reason, end.type, end.detail);
		if (!m->cell.stays) {                   /* =7: whatever the reason was, once more with an APN */
			if (error == (int)CELL_NOT_YET) {
				cell_step(m, CellStart, MP_CELL_AGAIN_MS);
				return 0;
			}
			if (m->cell.with_apn) {
				return EIO;
			}
			m->cell.with_apn = true;
			TELL("cell: once more, with an APN of %u characters instead of the default profile", (unsigned)strnlen(m->cell.apn,
			    sizeof(m->cell.apn)));
			cell_step(m, CellStart, 0);
			return 0;
		}
		/* =8, only when it was the APN, for the first session and for every later one: the default profile, the one that was written or the
		 * home network's, then the next that is written. One that has worked begins with the default profile again. */
		if (error > 0 && cell_apn_refused(end.type, end.detail)) {
			if (m->cell.with_apn && !m->cell.apn_worked) {
				m->cell.no_apn = true;
				m->cell.why = WhyApn;
				TELL("cell: REFUSED FOR ITS APN again: kern.wuji_cell_apn takes another");
			} else if (m->cell.with_apn) {
				m->cell.with_apn = m->cell.apn_worked = false;
				cell_again(m, 0);
			} else if (__atomic_load_n(&mp_apn_set, __ATOMIC_RELAXED)) {
				cell_with_apn(m, kEmpty);
			} else {
				cell_step(m, CellHome, 0);
			}
			return 0;
		}
	}
	return EIO;
}

static int
cell_done(struct mp_run *m, const QcomQmiMessage *msg)
{
	const unsigned ask = m->cell.asking;
	const uint32_t now = ms_since(m->started);
	uint32_t size = 0;

	switch (ask) {
	case CellCard:
		return cell_card_told(m, msg);
	case CellSlots:
		return cell_slots_told(m, msg);
	case CellServing:
		return cell_serving_told(m, msg);
	case CellHome: {
		const unsigned home = cell_home_read(msg);
		TELL("cell: the home network: %s", cell_homes[home].name);
		cell_with_apn(m, cell_homes[home].apn);
		return 0;
	}
	case CellMode: {
		const uint8_t *v = qcom_qmi_tlv(msg, 1, &size);
		TELL("cell: the operating mode was %d", v && size == 1 ? v[0] : -1);
		cell_step(m, cell_to_online(m), 0);
		return 0;
	}
	}
	STEP("cell: %s: done in %u ms", cell_asks[ask].name, now - m->cell.asked_at);
	switch (ask) {
	case CellProvision:
	case CellSlot:
		cell_again(m, MP_CELL_LOOK_MS);
		return 0;
	case CellUse:
		return cell_used(m);
	case CellOnline:
		m->cell.online_at = now;
		m->cell.way = m->cell.net_from = m->cell.own_due = 0;
		m->cell.only = false;           /* that brings back what was allowed before; if not: cell_4g_holds() */
		cell_step(m, CellServing, 0);
		return 0;
	case CellLow:
		cell_step(m, CellOnline, MP_CELL_LOW_MS);
		return 0;
	case CellRegister:
		if (m->cell.stays) {
			cell_again(m, MP_CELL_LOOK_MS);
		} else {
			cell_step(m, CellServing, MP_CELL_LOOK_MS);
		}
		return 0;
	case CellFormat: {
		const uint8_t other = cell_format_other(msg);
		if (other) {
			TELL("cell: THE MODEM TAKES ANOTHER DATA FORMAT: TLV %#x", other);
			return ENOTSUP;
		}
		break;
	}
	case CellStart:
		m->cell.handle = cell_number(msg, 1);
		if (!m->cell.handle) {
			TELL("cell: a session without a handle");
			return EIO;
		}
		break;
	case CellSettings: {
		const struct cell_settings s = m->cell.net = cell_settings_read(msg);
		m->cell.to = s.dns1 ? s.dns1 : s.dns2 ? s.dns2 : s.gateway;
		TELL("cell: THE SESSION IS UP: address %d, gateway %d, mask %d, DNS %d %d (1: told), MTU %u, %u ms after the start", s.address != 0,
		    s.gateway != 0, s.mask != 0, s.dns1 != 0, s.dns2 != 0, s.mtu, now);
		if (!s.address || (!m->cell.to && m->value == 7)) {
			TELL("cell: no address, or nobody to ping");
			return EADDRNOTAVAIL;
		}
		break;
	}
	}
	m->cell.resume += ask == m->cell.resume && ask < CellStart;
	cell_step(m, ask + 1, 0);
	return 0;
}

/* =8: nobody has said what became of the dial, counted from when it went out, whoever waits for what by now. Once: then this try is over. */
static bool
cell_dial_over(struct mp_run *m)
{
	const bool over = m->cell.dial.out && m->cell.dial.at && !m->cell.lost && ms_since(m->started) - m->cell.dial.at >= MP_CELL_DIAL_S * 1000u;
	if (over) {
		m->cell.waiting = false;
		m->cell.step = CellStart;       /* that is what has failed */
		(void)cell_trouble(m, ETIMEDOUT);
	}
	return over;
}

/* Who has ended a session, by the reason that came with it (libqmi's qmi-enums-wds.h). Its numbers from 114 to 127 of 3GPP's are not in 3GPP's list, and
 * their names do not tell. */
static const char *
cell_ended_by(struct cell_end end)
{
	const unsigned detail = end.detail;
	switch (end.type) {
	case 2:                                 /* the modem's own causes, but 206: "network initiated", and 204: "unknown" */
		return detail == 206 ? kNetworkEnd : detail == 204 ? kEnded : kModemEnd;
	case 3:                                 /* 1067, 1068: a detach the network has asked for; 1028 to 1030: not attached to 4G */
		return detail == 1067 || detail == 1068 ? kNetworkEnd : detail >= 1028 && detail <= 1030 ? kModemEnd : kEnded;
	case 6:                                 /* 3GPP's, but 128: a detach or a hang-up of our own */
		return detail < 114 ? kNetworkEnd : detail == 128 ? kModemEnd : kEnded;
	}
	return kEnded;
}

static void
cell_answered(struct mp_run *m, uint32_t node, uint32_t port, const uint8_t *data, uint32_t length)
{
	QcomQmiMessage msg;
	uint32_t size = 0;

	if (qcom_qmi_parse(data, length, &msg)) {
		return;
	}
	if (msg.type == QCOM_QMI_INDICATION) {
		const uint8_t *v = qcom_qmi_tlv(&msg, 1, &size);
		if (m->cell.stays && node == m->cell.at[CellUim].node && port == m->cell.at[CellUim].port) {
			cell_changed(m, true);          /* none was asked for: whatever it is about */
		}
		if (msg.message == CELL_DISCONNECT && v && size && v[0] == 1 && node == m->cell.dial.node && port == m->cell.dial.port) {
			m->cell.dial.handle = 0;        /* ended before its service was back. A dial without a handle may have a session yet */
		}
		if (msg.message == CELL_DISCONNECT && v && size && v[0] == 1 && m->cell.handle && !m->cell.leaving &&
		    node == m->cell.at[CellWds].node && port == m->cell.at[CellWds].port) {
			m->cell.end = cell_end_read(&msg);
			const char *const by = cell_ended_by(m->cell.end);
			if (!m->cell.stays) {
				TELL("cell: THE SESSION IS OVER: %s", by);
				m->cell.err = ENETDOWN;
			} else {
				m->cell.handle = 0;
				if (m->cell.step != CellStop) {         /* else we are hanging it up */
					m->cell.lost = m->cell.lost ? m->cell.lost : by;
				}
			}
		}
		return;
	}
	const unsigned ask = m->cell.asking, s = cell_asks[ask].service;
	const int error = cell_result(&msg);
	const bool dial = m->cell.dial.number && msg.type == QCOM_QMI_RESPONSE && msg.transaction == m->cell.dial.number &&
	    msg.message == cell_asks[CellStart].message && node == m->cell.dial.node && port == m->cell.dial.port;
	const uint32_t handle = dial && !error ? cell_number(&msg, 1) : 0;
	if (dial && !m->cell.leaving) {
		(void)cell_dial_over(m);                /* its time was over before this look */
	}
	if (dial && (error > 0 || handle)) {
		m->cell.dial.out = false;               /* its end, however late; an answer without a result or a handle is none */
		m->cell.dial.number = 0;
	}
	if (msg.type != QCOM_QMI_RESPONSE || !m->cell.waiting || msg.transaction != m->cell.number || msg.message != cell_asks[ask].message ||
	    node != m->cell.at[s].node || port != m->cell.at[s].port) {
		/* Late, twice, or not ours. But a dial given up that has worked after all is hung up before the next one, where it was dialled: a
		 * service at another port has taken its number with it. */
		if (handle && m->cell.stays && !m->cell.leaving && !m->cell.at[CellWds].port) {
			m->cell.dial.handle = handle;
		} else if (handle && m->cell.stays && !m->cell.leaving) {
			m->cell.handle = handle;
			if (!m->cell.lost) {            /* else that hangs it up */
				cell_step(m, CellStop, 0);
			}
		}
		return;
	}
	m->cell.waiting = false;
	if (m->cell.leaving) {
		m->cell.refusal = error;                /* for park_ask() */
		TELL("cell: %s: error %d (0: done), after %u ms", cell_asks[ask].name, error, ms_since(m->started) - m->cell.asked_at);
		return;
	}
	park_mark(m, ParkAnswer);
	if (ask == CellStop) {
		if (!error || error == (int)CELL_NO_EFFECT || error == (int)CELL_BAD_HANDLE) {
			m->cell.handle = 0;
			cell_again(m, m->cell.pause);
		} else {                                /* it may be there yet: asked again after a pause, and nothing is dialled */
			m->cell.refusal = error;
			m->cell.lost = cell_asks[CellStop].name;
		}
		return;
	}
	if (ask == Cell4G || ask == CellOwn) {
		cell_rats_told(m, error);
		return;
	}
	if (ask == CellSlot) {
		m->cell.switch_error = error < 0 && m->cell.stays ? 0 : error;
	} else if (ask == CellProvision) {
		m->cell.provision_error = error;
	}
	/* Something has happened since it was asked: only what it has begun is kept. What becomes of CellUse is told once (cell_used()). */
	if (m->cell.stays && m->cell.step_gen != m->cell.gen && ask != CellUse) {
		m->cell.handle = handle ? handle : m->cell.handle;
		if (dial && !handle) {
			m->cell.refusal = error;
			m->cell.lost = m->cell.lost ? m->cell.lost : cell_asks[CellStart].name;         /* with the pause of every other one */
		}
		return;
	}
	const bool good = !error || (error == (int)CELL_NO_EFFECT && cell_asks[ask].changes && ask != CellStart);
	const int err = good ? cell_done(m, &msg) : cell_refused(m, &msg, error);
	m->cell.err = m->cell.err ? m->cell.err : cell_trouble(m, err);
}

/* A packet: in =8 for the interface. The answers to our own are matched against what was sent; everything else is only counted. */
static void
cell_packet(void *ctx, const uint8_t *packet, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	if (m->value == 8) {
		m->cell.received++;
		__atomic_fetch_add(&mp_received_bytes, length, __ATOMIC_RELAXED);
		if (m->cell.up_at) {            /* a late one is of no use to the next session */
			NET(wuji_cell_receive, packet, length);
		}
		if (m->cell.pinged || m->cell.leaving) {        /* parked: the last session's */
			return;
		}
	}
	const int n = cell_reply(packet, length, m->cell.net.address, m->cell.to);
	if (n < 0 || !(m->cell.sent & 1u << n) || m->cell.back & 1u << n) {
		m->cell.others++;
		return;
	}
	m->cell.back |= 1u << n;
	park_mark(m, ParkTrip);
	const uint32_t took = ms_since(m->cell.sent_at[n]);
	if (n == (int)CELL_NAME) {
		TELL("cell: THE DNS SERVER HAS ANSWERED after %u ms", took);
	} else {
		m->cell.pings++;
		TELL("cell: PING %u ANSWERED after %u ms", n + 1, took);
	}
}

/* What has come in, and what the IPA has taken. */
static void
cell_poll(struct mp_run *m)
{
	const uint32_t before = m->cell.received;
	const bool room = wuji_ipa_poll(cell_packet, m);
	if (m->cell.received != before && m->cell.up_at) {      /* =8 only */
		NET(wuji_cell_receive_flush);
	}
	if (room && m->cell.up_at) {
		NET(wuji_cell_room);
	}
}

/* =8: the session is there, for the interface. */
static void
cell_up(struct mp_run *m)
{
	const struct wuji_cell_session s = {m->cell.net.address, m->cell.net.dns1, m->cell.net.dns2, m->cell.net.mtu};
	m->cell.up_at = ms_since(m->started);
	m->cell.look = m->cell.up_at + (cell_watched(m) ? MP_CELL_SEEK_MS : MP_CELL_LONG_MS);
	m->cell.look_net = false;
	m->cell.settled = true;
	m->cell.apn_worked = m->cell.with_apn;
	m->cell.why = WhyNone;
	park_mark(m, ParkSession);
	NET(wuji_cell_session, &s);
	(void)s;
}

/* =8 with a session, once a minute, at first more often: is the card there, and then, whatever that has said, do we roam? No answer is none. */
static void
cell_look(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started);
	if (m->cell.waiting && now - m->cell.asked_at >= cell_asks[CellServing].seconds * 1000u) {
		m->cell.waiting = false;
	}
	if (m->cell.waiting) {
		return;
	}
	const bool net = m->cell.look_net && m->cell.at[CellNas].port;  /* also when the card took all the time there was */
	if (now >= m->cell.look && !net) {
		m->cell.look = now + (cell_watched(m) ? MP_CELL_SEEK_MS : MP_CELL_LONG_MS);
		m->cell.look_gen = m->cell.gen;
		m->cell.look_net = true;
		cell_again(m, 0);
	} else if (net) {
		(void)cell_ask(m, CellServing);
		m->cell.look_net = !m->cell.waiting;
	}
}

static int
cell_ping(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started), name = m->cell.net.dns1 | m->cell.net.dns2 ? 1u << CELL_NAME : 0;
	const uint32_t all = name | ((1u << CELL_PINGS) - 1);

	if (!m->cell.open) {
		if (cell_next(m, "the IPA's filter tables written again and their caches flushed, then the first packets")) {
			return 0;
		}
		m->cell.open = true;
		wuji_ipa_data(true);
		m->cell.since = ms_since(m->started);
		if (m->value == 8) {
			cell_up(m);
		}
		return 0;
	}
	if (m->value == 8) {
		cell_look(m);
		if (m->cell.pinged || !m->cell.to) {
			mp_quiet = m->cell.pinged = true;
			return 0;
		}
	}
	for (unsigned n = 0; n <= CELL_NAME; n++) {
		uint8_t packet[CELL_PING_BYTES];
		/* the question once more with every ping until it is answered */
		const bool again = n == CELL_NAME && !(m->cell.back & name) && m->cell.sent != all && ms_since(m->cell.sent_at[n]) >= MP_CELL_PING_MS;
		if ((m->cell.sent & 1u << n && !again) || !(all & 1u << n) || now - m->cell.since < (n == CELL_NAME ? 0 : n * MP_CELL_PING_MS)) {
			continue;
		}
		const uint32_t bytes = n == CELL_NAME ? cell_query(packet, m->cell.net.address, m->cell.to) :
		    cell_echo(packet, m->cell.net.address, m->cell.to, n);
		const uint64_t t = mach_absolute_time();
		if (wuji_ipa_transmit(packet, bytes)) {
			break;                  /* the next look; what is wrong with the ring wuji_ipa_watch() tells */
		}
		m->cell.sent |= 1u << n;
		m->cell.sent_at[n] = t;
	}
	if (m->cell.back != all && (m->cell.sent != all || ms_since(m->cell.sent_at[CELL_PINGS - 1]) < MP_CELL_LATE_MS) &&
	    (m->value == 7 || now - m->cell.since < MP_CELL_PINGS_MS)) {
		return 0;
	}
	TELL("cell: pings answered %u of %u, the DNS question %s, %u other packets", m->cell.pings, CELL_PINGS,
	    !name ? kNotAsked : m->cell.back & name ? kAnswered : kTftpNoAnswer, m->cell.others);
	if (!m->cell.pings) {
		TELL("cell: NOT ONE PING WAS ANSWERED");
	}
	if (park_returns(m) && !mp_park.redone && !m->cell.back) {       /* once: its port, format or binding may be gone without a word */
		mp_park.redone = true;
		m->cell.sent = 0;
		m->cell.resume = CellPort;
		m->cell.lost = kNoWay;
		return 0;
	}

	if (m->value == 8) {                    /* only told of */
		mp_quiet = m->cell.pinged = true;
		return 0;
	}
	m->cell.done = m->cell.back != 0;
	return m->cell.done ? 0 : EHOSTUNREACH;
}

/* =8: all of it so far, every ten minutes and at the end. */
static void
cell_counts(struct mp_run *m)
{
	const uint32_t full = __atomic_load_n(&mp_full, __ATOMIC_RELAXED), sent = __atomic_load_n(&mp_sent, __ATOMIC_RELAXED) - full;
	WUJI_LOG("mpss: cell: %u min, session %d, radio %u: sent %u packets, %llu bytes, the ring full %u times; received %u packets, %llu bytes; "
	    "begun again %u times\n", ms_since(m->started) / 60000, m->cell.up_at != 0, m->cell.radio, sent,
	    (unsigned long long)__atomic_load_n(&mp_sent_bytes, __ATOMIC_RELAXED), full, m->cell.received,
	    (unsigned long long)__atomic_load_n(&mp_received_bytes, __ATOMIC_RELAXED), m->cell.redials);
}

/* =8: how long until the next look at everything. A packet in either direction, the modem's requests for files among them, makes it 1 ms. */
static uint32_t
cell_pace(struct mp_run *m)
{
	const uint32_t now = ms_since(m->started), sent = __atomic_load_n(&mp_sent, __ATOMIC_SEQ_CST);
	const uint32_t moved = sent + m->cell.received + m->qrtr.rx_packets + m->qrtr.tx_packets;
	if (moved != m->cell.moved) {
		m->cell.moved = moved;
		m->cell.moved_at = now;
	}
	m->cell.sent_seen = sent;
	return m->q_count || now - m->cell.moved_at < MP_BUSY_MS ? 1 : now - m->cell.moved_at < MP_CALM_MS ? 10 : 50;
}

/* A longer sleep is cut short by wuji_cell_transmit(): whichever of the two comes second sees what the first has written. */
static void
doze(struct mp_run *m, uint32_t ms)
{
	if (ms == 1) {
		IOSleep(1);
		return;
	}
	assert_wait_timeout((event_t)&mp_dozing, THREAD_UNINT, ms, NSEC_PER_MSEC);
	__atomic_store_n(&mp_dozing, true, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&mp_sent, __ATOMIC_SEQ_CST) != m->cell.sent_seen) {
		thread_wakeup((event_t)&mp_dozing);
	}
	thread_block(THREAD_CONTINUE_NULL);
	__atomic_store_n(&mp_dozing, false, __ATOMIC_SEQ_CST);
}

/* WujiCell.h. The network stack's threads, several at once. */
int
wuji_cell_transmit(const uint8_t *packet, size_t length, const uint32_t *turns, uint32_t turn)
{
	const int err = wuji_ipa_transmit_in(packet, length, turns, turn);
	if (!err) {
		__atomic_fetch_add(&mp_sent_bytes, length, __ATOMIC_RELAXED);
	} else if (err == ENOBUFS) {
		__atomic_fetch_add(&mp_full, 1, __ATOMIC_RELAXED);
	} else {
		return err;
	}
	__atomic_fetch_add(&mp_sent, 1, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&mp_dozing, __ATOMIC_SEQ_CST) && __atomic_exchange_n(&mp_dozing, false, __ATOMIC_SEQ_CST)) {
		thread_wakeup((event_t)&mp_dozing);
	}
	return err;
}

/* =8, beside the steps, which stand while it is on its way to GLINK: with a session, or before a dial that is not with 4G alone, the modem is told that
 * what it was allowed before holds again. true: that was this turn. */
static bool
cell_gives_back(struct mp_run *m, uint32_t now, bool parks)
{
	const bool mine = m->cell.giving && m->cell.said;       /* GLINK has not taken it yet; else that is about the step's */
	m->cell.giving = m->cell.only && now >= m->cell.own_due &&
	    (m->cell.up_at || ((m->cell.flip || m->cell.online_at) && m->cell.way < Way4G && !m->cell.handle)) && m->cell.step != CellStop &&
	    !parks && !m->cell.waiting && mine == m->cell.said && m->cell.at[CellNas].port;
	m->cell.said &= !mine || m->cell.giving;
	return m->cell.giving && !cell_ask(m, CellOwn);
}

/* One look, once the two IPA drivers have agreed. 0, or why the modem is to be stopped. */
static int
cell_turn(struct mp_run *m)
{
	if (m->cell.stays && m->cell.handle && m->cell.resume < CellStart && m->cell.step != CellStop && !m->cell.lost) {
		m->cell.lost = kServiceGone;            /* its port, format or binding */
	}
	if (m->cell.lost) {                     /* before the look at what has come in: that is not for the interface any more */
		cell_redial(m);
		return 0;
	}
	if (m->cell.open || m->cell.settled || mp_park.let_at) {
		cell_poll(m);
	}
	if (m->cell.step == CellStop && !m->cell.handle && !m->cell.waiting) {  /* the network was faster */
		cell_again(m, m->cell.pause);
	}
	const uint32_t now = ms_since(m->started);
	const bool parks = (__atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE) & 15) == ParkAsked;       /* then neither of the two is sent any more */
	if (m->cell.waiting && (m->cell.asking == Cell4G || m->cell.asking == CellOwn) && now - m->cell.asked_at >= cell_asks[CellOwn].seconds * 1000u) {
		m->cell.waiting = false;
		cell_rats_told(m, -1);
	}
	/* A step of an older generation is not sent any more; and the check before a dial, and before its session is the interface's. */
	if (m->cell.stays && !m->cell.waiting && m->cell.step != CellStop && (m->cell.step_gen != m->cell.gen || (m->cell.checked != m->cell.gen &&
	    (m->cell.step == CellStart || (m->cell.step == CellPing && !m->cell.up_at))))) {
		cell_again(m, m->cell.up_at || now >= m->cell.due ? 0 : m->cell.due - now);
	}
	const unsigned step = m->cell.step, s = cell_asks[step].service;

	if (!m->cell.began) {
		m->cell.began = true;
		m->cell.card_from = m->cell.since = now;
		if (m->value == 8) {                    /* for whoever wrote the 8 */
			TELL("the modem is up, no session yet, after %u ms", now);
			m->cell.stays = true;
			m->cell.resume = CellPort;
			m->cell.moved_at = m->cell.summed = now;
			mp_run_ms = MP_NO_LIMIT;
			__atomic_store_n(&mp_up, true, __ATOMIC_RELEASE);
		}
		TELL("cell: from here on: the card, the network, a session, after %u ms", now);
	}
	if (m->cell.stays && now - m->cell.summed >= MP_CELL_SUM_MS) {
		m->cell.summed = now;
		cell_counts(m);
	}
	if (cell_4g_over(m) || cell_gives_back(m, now, parks)) {
		return 0;
	}
	if (step == CellPing) {
		return cell_ping(m);
	}
	if (!m->cell.stays && step <= CellProvision && now - m->cell.card_from >= MP_CELL_CARD_MS) {
		TELL("cell: NO CARD READY in %u ms", MP_CELL_CARD_MS);
		return ETIMEDOUT;
	}
	if (!m->cell.stays && (step == CellServing || step == CellRegister) && now - m->cell.online_at >= MP_CELL_NETWORK_MS) {
		TELL("cell: NOT REGISTERED in %u ms", MP_CELL_NETWORK_MS);
		return ETIMEDOUT;
	}
	mp_quiet |= m->cell.why != WhyNone && step < CellPort && now - m->cell.card_from >= MP_CELL_LONG_MS;    /* it may wait for days */
	if (cell_dial_over(m)) {
		STEP("cell: %s: NO ANSWER in %u s", cell_asks[CellStart].name, MP_CELL_DIAL_S);
		return 0;
	}
	if (m->cell.waiting) {
		if (now - m->cell.asked_at < cell_asks[step].seconds * 1000u || (step == CellStart && m->cell.stays)) {
			return 0;
		}
		STEP("cell: %s: NO ANSWER in %u s", cell_asks[step].name, cell_asks[step].seconds);
		return step == CellUse ? cell_used(m) : ETIMEDOUT;
	}
	if (m->cell.no_apn && __atomic_load_n(&mp_apn_set, __ATOMIC_RELAXED) != m->cell.apn_seen) {
		m->cell.no_apn = false;
		cell_with_apn(m, kEmpty);
		return 0;
	}
	if (m->cell.held || m->cell.no_apn || ((m->cell.dial.out || m->cell.dial.handle) && m->cell.stays)) {
		return 0;
	}
	if (now < m->cell.due || (step == Cell4G && parks)) {
		return 0;
	}
	if (!m->cell.at[s].port) {
		if (now - m->cell.since < MP_SERVICE_MS) {
			return 0;
		}
		STEP("cell: %s: SERVICE %u IS NOT THERE", cell_asks[step].name, cell_services[s].number);
		return step == CellUse ? cell_used(m) : ETIMEDOUT;
	}
	const uint32_t missing = m->cell.stays ? m->cell.missing : m->cell.online_at;
	if (step == CellServing && !m->cell.again && missing && now - missing >= MP_CELL_REGISTER_MS) {
		cell_step(m, CellRegister, 0);
	}
	return cell_ask(m, m->cell.step);
}

/* ---- =8: the modem parked (mp_park) ---- */

/* What the modem has written last, only read: another number once there is more. */
static uint32_t
park_word(const struct mp_run *m)
{
	const int ipa = qcom_smp2p_find_in(&m->p2p, kIpa);
	const uint32_t v[] = {*m->glink.rx.head, m->slave, ipa < 0 ? 0 : qcom_smp2p_in_value(&m->p2p, ipa), wuji_ipa_came()};
	uint32_t sum = 0;
	for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); i++) {
		sum = (sum ^ v[i]) * 16777619u;
	}
	return sum;
}

/* 0: the modem has done it, or there was nothing to do; EINPROGRESS: it has not answered yet. */
static int
park_ask(struct mp_run *m, unsigned ask)
{
	if (!m->cell.at[cell_asks[ask].service].port) {
		return ENOTCONN;
	}
	if (mp_park.asked != ask || m->cell.unsent) {
		mp_park.asked = ask;
		m->cell.said = false;
		m->cell.refusal = -EINPROGRESS;         /* no answer of the modem's: its service may go first */
		return cell_ask(m, ask) ? EIO : EINPROGRESS;
	}
	return m->cell.waiting ? EINPROGRESS : !m->cell.refusal || m->cell.refusal == (int)CELL_NO_EFFECT ||
	    (ask == CellStop && m->cell.refusal == (int)CELL_BAD_HANDLE) ? 0 : EIO;
}

/* What is not taken yet, on either side; ParkMet: nothing. */
static uint32_t
park_left(const struct mp_run *m)
{
	const int link = qcom_glink_quiet(&m->glink);
	for (unsigned i = 0; i < QCOM_TFTP_TRANSFERS; i++) {
		if (m->tftp.transfer[i].used) {
			return ParkFiles;
		}
	}
	return link == 1 ? ParkLink : link == 2 ? ParkFifo : link || m->q_count ? ParkOwed : !m->ipa.complete || !wuji_ipa_idle() ? ParkIpa : ParkMet;
}

/* What keeps it from being quiet; ParkMet: nothing any more. *err: and never will let it. */
static uint32_t
park_unmet(struct mp_run *m, uint32_t now, int *err)
{
	if (m->cell.handle && (*err = park_ask(m, CellStop))) {
		return ParkHangUp;
	}
	m->cell.handle = 0;
	if (!mp_park.low_at && (*err = park_ask(m, CellLow))) {
		return ParkLow;
	}
	mp_park.low_at = mp_park.low_at ? mp_park.low_at : now;
	const uint32_t word = park_word(m), left = park_left(m);
	mp_park.still = word != mp_park.word ? now : mp_park.still;
	mp_park.word = word;
	return left ? left : now - mp_park.low_at < MP_PARK_LOW_MS || now - mp_park.still < MP_PARK_STILL_MS ? ParkWord : ParkMet;
}

/* On the way to a session as after a start, but for what is done once a boot, the card that was chosen and why there was no session. A handle that is
 * still there is hung up first. */
static void
park_back(struct mp_run *m)
{
	if (m->cell.open || m->cell.settled) {          /* cell_down() would not know of it any more */
		wuji_ipa_data(false);
	}
	m->question_from = (m->question_from + MP_QUESTIONS) % 0x8000;  /* an answer that was left lying is none */
	m->cell.leaving = m->cell.settled = m->cell.open = m->cell.pinged = m->cell.look_open = false;
	m->cell.told = m->cell.missing = m->cell.online_at = m->cell.pause = m->cell.own_due = m->cell.way = 0;
	m->cell.radio = m->cell.place = 0;
	m->cell.country = 0;
	m->cell.refusal = 0;
	m->cell.end = (struct cell_end){0, 0, 0};
	m->cell.lost = NULL;
	memset(m->cell.extra_asked, 0, sizeof(m->cell.extra_asked));
	m->cell.card_from = ms_since(m->started);
	cell_changed(m, false);
	cell_aloud();
	if (m->cell.handle) {
		cell_step(m, CellStop, 0);
	} else {
		cell_again(m, 0);
	}
}

/* Before anything else of a turn. The disk stops while the tablet goes to sleep: neither that the modem is gone nor the word to stop is acted on
 * until it is let go. */
static bool
park_held(struct mp_run *m)
{
	const uint32_t state = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE);
	const bool held = (state & 15) == ParkQuiet && (int)park_seen()[ParkSeconds] == MP_PARK_SLEEP &&
	    __atomic_load_n(&mp_park.let, __ATOMIC_ACQUIRE) != state >> 16;
	if (held) {
		__atomic_store_n(&mp_park.run, m, __ATOMIC_RELEASE);
	}
	return held;
}

/* Before each look at what the modem has written, and behind park_gone(). true: nobody looks. Once it is time the doorbells come first. */
static bool
park_waits(struct mp_run *m)
{
	const uint32_t state = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE), held = ms_since(m->started) - mp_park.still;
	if ((state & 15) != ParkQuiet) {
		return false;
	}
	const uint32_t word = park_word(m), *const seen = park_seen();
	const int seconds = (int)seen[ParkSeconds];
	if (word != mp_park.word) {
		mp_park.word = word;
		park_note(ParkCame, seen[ParkCame] + 1);
		park_note(ParkFirst, seen[ParkFirst] ? seen[ParkFirst] : MAX(held, 1u));
	}
	if (__atomic_load_n(&mp_park.let, __ATOMIC_ACQUIRE) != state >> 16 && held < (uint32_t)MAX(seconds, -seconds) * 1000u) {
		return seconds < 0;
	}
	wr32(mp_ipcc, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(MP_IPCC_CLIENT, QCOM_IPCC_SIGNAL_SMP2P));
	wr32(mp_ipcc, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(MP_IPCC_CLIENT, QCOM_IPCC_SIGNAL_GLINK_QMP));
	mp_park.let_at = ms_since(m->started);
	park_note(ParkHeld, held);
	(void)park_to(state, 0, ParkMet, ParkBack);
	return false;
}

/* Every turn of =8, behind the steps to a session, which wait while cell.leaving. */
static void
park_turn(struct mp_run *m)
{
	const uint32_t state = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE), at = state & 15, now = ms_since(m->started);
	const bool let = __atomic_load_n(&mp_park.let, __ATOMIC_ACQUIRE) == state >> 16;
	uint32_t unmet = state >> 4 & 15;
	int err = 0;

	__atomic_store_n(&mp_park.tied, m->cell.dial.out || m->cell.dial.handle || m->cell.leaving, __ATOMIC_RELEASE);
	if (at == ParkAsked) {
		const bool dial = m->cell.dial.out || m->cell.dial.handle;      /* it may have a session yet that nobody could hang up */
		unmet = dial ? ParkDial : ParkBusy;
		if (dial || let) {
			(void)park_to(state, let ? ECANCELED : EAGAIN, unmet, ParkOver);
		} else if (!m->ipa.complete || m->cell.waiting) {
			(void)park_to(state, 0, unmet, ParkAsked);
		} else if (park_to(state, 0, ParkMet, ParkTaken)) {
			bzero(&mp_park.from, sizeof(mp_park) - offsetof(typeof(mp_park), from));
			for (unsigned i = ParkAnswer; i < ParkSeen; i++) {
				park_note(i, 0);        /* the last round's, had it not ended when this one began */
			}
			mp_park.from = now;
			m->cell.sent = m->cell.back = m->cell.pings = m->cell.others = 0;       /* a ping's answer is none of the next session */
			(void)cell_over(m);
			m->cell.leaving = true;
		}
		return;
	}
	if (!park_on()) {
		return;
	}
	if (m->cell.leaving) {
		cell_poll(m);
	}
	if (at == ParkTaken) {
		if (!let && now - mp_park.from < MP_PARK_MS) {
			unmet = park_unmet(m, now, &err);
		}
		const uint32_t is = ms_since(m->started);       /* a request takes its time, too: quiet too late is not quiet */
		err = let ? ECANCELED : err && err != EINPROGRESS ? err : is - mp_park.from >= MP_PARK_MS ? ETIMEDOUT : 0;
		if (err) {
			mp_park.let_at = is;
			TELL("park: NOT QUIET: error %d, kept by \"%s\"", err, kUnmet[unmet]);
			(void)park_to(state, (uint32_t)err, unmet, ParkBack);
		} else if (unmet) {
			(void)park_to(state, 0, unmet, ParkTaken);
		} else {
			mp_park.still = is;
			park_note(ParkQuietMs, is - mp_park.from);
			TELL("park: QUIET after %u ms, for %d s (below 0: nobody listens)", is - mp_park.from, (int)park_seen()[ParkSeconds]);
			(void)park_to(state, 0, ParkMet, ParkQuiet);
		}
	} else if (at == ParkBack && m->cell.leaving) {
		const uint32_t left = park_left(m);
		if (left && now - mp_park.let_at >= MP_SEND_MS) {
			TELL("park: ON THE WAY BACK WITH \"%s\" LEFT: GLINK %d (0: nothing), %u packets of ours, the IPA %d (1: nothing)", kUnmet[left],
			    qcom_glink_quiet(&m->glink), m->q_count, wuji_ipa_idle());
		}
		if (!left || now - mp_park.let_at >= MP_SEND_MS) {
			park_back(m);
		}
	} else if (at == ParkBack) {
		const uint32_t *const seen = park_seen();
		park_note(ParkStep, m->cell.step);
		if (seen[ParkTrip] || now - mp_park.let_at >= MP_PARK_BACK_MS) {
			TELL("park: quiet for %u ms, the modem came %u times meanwhile, first after %u ms; back: an answer after %u ms, registered %u, a session "
			    "%u, a round trip %u (0: not yet), at \"%s\"", seen[ParkHeld], seen[ParkCame], seen[ParkFirst], seen[ParkAnswer], seen[ParkReg],
			    seen[ParkSession], seen[ParkTrip], cell_asks[m->cell.step].name);
			(void)park_to(state, state >> 8 & 0xff, unmet, ParkOver);
		}
	}
}

/* Data for a port of ours that is no service. */
static void
other_port(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	(void)q;
	if (port == MP_QMI_PORT) {
		question_answered(m, node, from, data, length);
	} else if (port == MP_IPA_ASK_PORT) {
		ipa_answered(m, node, from, data, length);
	} else if (port == MP_CELL_PORT) {
		cell_answered(m, node, from, data, length);
	} else if (port == MP_EXTRA_PORT) {
		cell_beside_told(m, node, from, data, length);
	} else {
		qcom_tftp_data(&m->tftp, port, node, from, data, length, ms_since(m->started));
	}
}

/* =3, service 64: the modem's own domain only; no other processor's services can be reached through us. */
static void
locator_request(void *ctx, QcomQrtr *q, uint32_t port, uint32_t node, uint32_t from, const uint8_t *data, uint32_t length)
{
	static const char *const services[] __attribute__((section("__DATA_CONST,__const"))) = {kGps, NULL};
	static const QcomPdDomain modem __attribute__((section("__DATA_CONST,__const"))) = {kModemPd, 180, services};
	struct mp_run *m = (struct mp_run *)ctx;
	QcomQmiMessage msg;
	uint8_t answer[96];

	if (qcom_qmi_parse(data, length, &msg) || msg.type != QCOM_QMI_REQUEST) {
		return;
	}
	m->locator++;
	uint32_t n = qcom_servloc_answer(&modem, 1, data, length, answer, sizeof(answer));
	if (!n) {
		mpss_refusal(answer, msg.transaction, msg.message);
		n = MPSS_REFUSAL_BYTES;
	}
	(void)qcom_qrtr_send_data(q, port, node, from, answer, n);
}

/* =3: the modem's router is gone or starts afresh; our hello and services are due again with its next. */
static void
router_reset(struct mp_run *m)
{
	qcom_tftp_stop(&m->tftp);
	while (m->q_count) {
		queue_pop(m);
	}
	m->qrtr.hello_sent = m->qrtr.hello_received = 0;
	for (unsigned i = 0; i < MP_QUESTIONS; i++) {
		m->question[i].asked = m->question[i].answered;         /* what had no answer is asked again */
		m->question[i].due = 0;
	}
	memset(m->cell.at, 0, sizeof(m->cell.at));      /* a session goes as WDS comes back */
	m->cell.err = m->cell.stays && m->cell.dial.out ? ENETDOWN : m->cell.err;       /* it may have a session yet, and nobody could hang it up */
	m->cell.dial.out = false;
	m->cell.dial.handle = 0;
	ipa_forget(m);
}

static void
router_control(void *ctx, QcomQrtr *q, uint32_t type, uint32_t node, uint32_t port, const uint32_t w[4])
{
	struct mp_run *m = (struct mp_run *)ctx;
	if (type == QCOM_QRTR_BYE) {
		router_reset(m);
	} else if (type == QCOM_QRTR_DEL_CLIENT) {
		qcom_tftp_gone(&m->tftp, w[0], w[1]);
	} else if (type == QCOM_QRTR_NEW_LOOKUP && q->hello_sent) {
		m->lookups++;
		qcom_qrtr_answer_lookup(q, node, port, w[0], w[1]);
	} else if (type == QCOM_QRTR_NEW_SERVER && (w[0] | w[1] | w[2] | w[3])) {
		if (m->servers++ < MP_SERVER_LINES) {
			WUJI_LOG("mpss: service %u v%u i%u\n", w[0], w[1] & 0xff, w[1] >> 8);
		}
		if (m->value == 3) {
			question_ask(m, w[0], w[2], w[3]);
		}
	}
	if (m->value > 3 && (type == QCOM_QRTR_NEW_SERVER || type == QCOM_QRTR_DEL_SERVER)) {
		question_service(m, type, w);
		ipa_service_moved(m, type, w);
		if (m->value >= 7) {
			cell_service_moved(m, type, w);
		}
	}
}

static void
channel_state(void *ctx, QcomGlinkChannel *c, int up)
{
	struct mp_run *m = (struct mp_run *)ctx;
	(void)c;
	WUJI_LOG("mpss: GLINK IPCRTR %d after %u ms\n", up, ms_since(m->started));
	if (up) {
		qcom_qrtr_start(&m->qrtr);
	} else if (m->value >= 3) {
		router_reset(m);
	}
}

static void
channel_data(void *ctx, QcomGlinkChannel *c, const uint8_t *data, uint32_t length)
{
	struct mp_run *m = (struct mp_run *)ctx;
	(void)c;
	m->moved_at = mach_absolute_time();
	(void)qcom_qrtr_receive(&m->qrtr, data, length);
}

static void
queue_send(struct mp_run *m)
{
	while (m->q_count && !park_gone(m)) {
		struct mp_packet *p = &m->queue[m->q_head];
		if (qcom_glink_send(&m->glink, m->channel, p->big ? p->big : p->data, p->length) != QcomGlinkOk) {
			break;                  /* no intent or no room yet: the next look */
		}
		queue_pop(m);
		m->queued_at = mach_absolute_time();
	}
}

/* One look at everything the modem may have written. The doorbells to us only have to be enabled: WujiSoccp.cpp's handler clears them. */
static void
service(struct mp_run *m)
{
	uint32_t size = 0, changed = 0;
	if (!m->p2p.in) {
		volatile uint32_t *in = (volatile uint32_t *)(volatile void *)item(MP_ITEM_IN, &size);
		if (in && size >= QCOM_SMP2P_ITEM_BYTES && !qcom_smp2p_check_in(in, 0, MP_PID)) {
			m->p2p.in = in;
			WUJI_LOG("mpss: the modem's SMP2P item is there after %u ms\n", ms_since(m->started));
		}
	}
	if (m->p2p.in) {
		const uint32_t was = m->slave;
		if (m->guard || park_on()) {
			(void)park_gone(m);
		} else if (qcom_smp2p_service(&m->p2p, kSlaveKernel, &m->slave, &changed)) {
			ring(QCOM_IPCC_SIGNAL_SMP2P);
		}
		if (m->slave != was) {
			WUJI_LOG("mpss: slave-kernel %#x after %u ms\n", m->slave, ms_since(m->started));
		}
	}
	if (!m->linked || m->gone) {
		return;
	}
	if (!m->glink.rx.data) {
		volatile uint8_t *rx = item(MP_ITEM_RX, &size);
		if (rx) {
			qcom_glink_set_rx(&m->glink, rx, size);
		}
	}
	(void)qcom_glink_poll(&m->glink);
	if (m->value >= 3 && m->q_count <= MP_TFTP_QUEUE) {
		qcom_tftp_tick(&m->tftp, ms_since(m->started));
	}
	queue_send(m);
	m->sent = m->asked && !m->q_count;
}

static int
link_start(struct mp_run *m)
{
	volatile uint32_t *d = (volatile uint32_t *)(volatile void *)item_make(MP_ITEM_DESC, 32);
	volatile uint8_t *fifo = d ? item_make(MP_ITEM_TX, MP_GLINK_FIFO) : NULL;
	const QcomGlinkClient client = {channel_state, channel_data};
	if (!fifo || !(m->intents = (uint8_t *)IOMallocData(MP_INTENT_SIZE * MP_INTENTS))) {
		return ENOMEM;
	}
	const QcomGlinkFifo tx = {&d[1], &d[0], fifo, MP_GLINK_FIFO}, rx = {&d[3], &d[2], NULL, 0};
	qcom_glink_init(&m->glink, tx, rx, glink_kick, NULL);
	qcom_qrtr_init(&m->qrtr, 1, qrtr_out, m);
	(void)qcom_qrtr_add_service(&m->qrtr, 14, 1, 1, rmtfs_request, m);   /* rmtfs, version 1, instance 0; our port 1 */
	if (m->value >= 3) {
		m->qrtr.control = router_control;
		m->qrtr.other = other_port;
		qcom_tftp_init(&m->tftp, &m->qrtr, &kTftpOwner, m);
		(void)qcom_qrtr_add_service(&m->qrtr, QCOM_TFTP_SERVICE, 1, 2, tftp_request, m);
		(void)qcom_qrtr_add_service(&m->qrtr, QCOM_SERVLOC_SERVICE, QCOM_SERVLOC_INSTANCE, 3, locator_request, m);
	}
	m->channel = qcom_glink_channel(&m->glink, kIpcrtr, MP_INTENT_SIZE, MP_INTENTS, m->intents, &client, m, 0);
	m->channel->wipes = 1;                  /* it may tell the numbers of the cards */
	m->linked = true;
	return 0;
}

static bool
told_to_stop(const struct mp_run *m)
{
	return m->value == 8 && __atomic_load_n(&mp_stop, __ATOMIC_ACQUIRE);
}

static int
watch(struct mp_run *m)
{
	bool told = false;                      /* =3: both questions answered */
	while (park_held(m) || ms_since(m->started) < MP_RUN_MS) {      /* asleep the time is not over either */
		if (park_held(m)) {
			IOSleep(10);
			continue;
		}
		const bool gone = park_gone(m);         /* before the word to stop: that is what the round has asked for */
		if (!gone && told_to_stop(m)) {
			WUJI_LOG("mpss: told to stop after %u ms\n", ms_since(m->started));
			return m->cell.stays ? 0 : ECANCELED;
		}
		stage(m, m->cell.up_at ? StageOnline : m->cell.stays ? StageWaiting : StageStarting);
		if (!gone && park_waits(m)) {
			IOSleep(10);
			continue;
		}
		service(m);
		told = m->question[MP_DMS].answered && m->question[MP_UIM].answered;
		if ((m->slave & MP_HANDOVER) && (m->held & 1u << StBus) && m->bus_tries < MP_BUS_TRIES) {
			m->bus_tries++;
			(void)bus_vote(m, false);
		}
		if (m->slave & MP_FATAL) {
			WUJI_LOG("mpss: THE MODEM FAILED after %u ms\n", ms_since(m->started));
			crash_reason();
			return EIO;
		}
		if (m->gone) {                          /* park_gone() has said why: its ipa entry is not looked at either */
			return EIO;
		}
		if ((m->slave & MP_READY) && !m->ready) {
			m->ready = true;
			WUJI_LOG("mpss: THE MODEM IS UP after %u ms\n", ms_since(m->started));
			NEXT("GLINK over SMEM items %u to %u", MP_ITEM_DESC, MP_ITEM_RX);
			const int err = link_start(m);
			if (err) {
				return err;
			}
		}
		if (m->value >= 3) {
			m->cell.unsent = m->cell.said ? m->cell.unsent : 0;     /* else no request waits, but for a pause or a service */
			if (m->q_lost || (m->q_count && ms_since(m->queued_at) > MP_SEND_MS) ||
			    (m->cell.unsent && ms_since(m->started) - m->cell.unsent > MP_SEND_MS)) {
				WUJI_LOG("mpss: CANNOT SEND: %u packets wait, %u lost\n", m->q_count + (m->cell.unsent != 0), m->q_lost);
				return EIO;
			}
			if (m->value == 3 && told && !m->q_count && ms_since(m->moved_at) > MP_QUIET_MS) {
				WUJI_LOG("mpss: both questions answered and the modem quiet: enough after %u ms\n", ms_since(m->started));
				return 0;
			}
		} else if (m->sent && ms_since(m->asked_at) > MP_AFTER_OPEN_MS) {
			return 0;
		}
		if (m->value > 3) {
			const int err = ipa_turn(m);
			if (err) {
				if (!m->ready) {
					crash_reason();
				}
				return err;
			}
			if (m->cell.done) {
				return 0;
			}
		}
		if (m->cell.stays) {
			park_turn(m);
			doze(m, cell_pace(m));
		} else {
			IOSleep(m->value >= 3 ? 1 : 5);
		}
	}
	WUJI_LOG("mpss: %u ms are over: ready %d, rmtfs asked %d, answered %d\n", MP_RUN_MS, m->ready, m->asked, m->sent);
	if (!m->ready) {
		crash_reason();
	}
	if (m->value >= 7) {
		TELL("cell: NOT DONE: it was at \"%s\"", m->ipa.complete ? cell_asks[m->cell.step].name : kInit);
	}
	if (m->value > 3) {
		told = m->value == 4 || (m->value < 7 && m->ipa.complete);      /* without the IPA it has ended before */
	}
	return (m->value >= 3 ? told : m->sent) ? 0 : ETIMEDOUT;
}

/* =8 is being stopped: all of it is over MP_DOWN_MS from the word to stop, or from now without one. Noticed late, the interface or a start having
 * kept it, leaving the network is what falls short first; the hardware has MP_DOWN_LEAST_MS all the same. */
static void
down_begins(struct mp_run *m)
{
	if (m->value == 8 && !mp_down_by) {
		const int64_t now = ms_since(m->started), gone = told_to_stop(m) ? ms_since(mp_told) : 0;
		mp_down_by = (uint32_t)MAX(now - gone + (int64_t)MP_DOWN_MS, now + (int64_t)MP_DOWN_LEAST_MS);
	}
}

/* There is something to end, and somebody to ask for it. */
static bool
cell_ends(const struct mp_run *m, unsigned ask)
{
	return (ask == CellStop ? m->cell.handle != 0 : m->cell.touched) && m->cell.at[cell_asks[ask].service].port &&
	    (m->slave & (MP_READY | MP_FATAL)) == MP_READY;
}

/* The way back, the modem still running, or gone: the interface first; nothing more is sent or read, the session stopped, low power; each
 * asked once. Without an answer the modem is stopped all the same. In =8 all of it ends in time for what comes behind it (MP_DOWN_MS). */
static void
cell_down(struct mp_run *m)
{
	if (m->linked && told_to_stop(m)) {
		service(m);                     /* what was there before that word counts: it may be the handle to hang up by */
	}
	stage(m, StageStopping);
	(void)cell_over(m);
	mp_quiet = false;
	down_begins(m);
	const uint32_t rest = MP_DOWN_MS - MP_LEAVE_MS, limit = mp_down_by ? 1000 : MP_CELL_DOWN_MS;
	const uint32_t by = !mp_down_by ? UINT32_MAX : mp_down_by > rest ? mp_down_by - rest : 0;
	mp_run_ms = ms_since(m->started) + 2 * MP_CELL_DOWN_MS + MP_CELL_OFF_MS;        /* its files are still served */
	m->cell.leaving = true;
	if (m->cell.open || m->cell.settled) {
		wuji_ipa_data(false);
	}
	for (unsigned i = 0; i < 2; i++) {
		const unsigned ask = i ? CellLow : CellStop;
		uint64_t t = mach_absolute_time();
		if (!cell_ends(m, ask)) {
			continue;
		}
		m->cell.said = false;                   /* that was another request's */
		if (cell_ask(m, ask)) {
			continue;
		}
		while ((m->cell.unsent ? cell_ends(m, ask) : m->cell.waiting && (m->slave & (MP_READY | MP_FATAL)) == MP_READY) && ms_since(t) < limit &&
		    ms_since(m->started) < by) {
			service(m);
			if (m->cell.unsent && cell_ends(m, ask)) {
				(void)cell_ask(m, ask);
			}
			IOSleep(1);
		}
		if (m->cell.unsent || m->cell.waiting) {
			TELL("cell: %s: %s", cell_asks[ask].name, kTftpNoAnswer);
			if (m->value == 8) {
				continue;               /* who does not answer does not leave either: the time is the stop's */
			}
		}
		for (t = mach_absolute_time(); i && (m->slave & (MP_READY | MP_FATAL)) == MP_READY && ms_since(t) < MP_CELL_OFF_MS &&
		    ms_since(m->started) < by;) {
			service(m);
			IOSleep(1);
		}
	}
}

/* The modem is to be stopped: so the round ends, whatever it is at, and nobody asks for another. */
static void
park_ends(struct mp_run *m)
{
	lck_mtx_lock(&mp_lock);
	__atomic_store_n(&mp_up, false, __ATOMIC_RELEASE);
	lck_mtx_unlock(&mp_lock);
	const uint32_t state = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE);
	if (park_on()) {
		const bool told = !park_gone(m) && told_to_stop(m);
		m->guard = true;
		if ((state & 15) == ParkQuiet) {
			park_note(ParkHeld, ms_since(m->started) - mp_park.still);
		}
		(void)park_to(state, told ? ECANCELED : EIO, state >> 4 & 15, ParkOver);
	}
}

/* qcom_q6v5_request_stop, then the PAS shutdown, both within the time left from the start. */
static int
modem_stop(struct mp_run *m)
{
	int err = 0;
	park_ends(m);
	if (m->value >= 7) {
		cell_down(m);
	}
	if (mp_run_ms) {
		mp_began = ms_since(m->started);
		TELL("stopping after %u ms: %u ms for its answer, %u ms for the shutdown, %u ms for its channels of the GSI", mp_began,
		    MP_STOP_MS - mp_began, MP_OFF_MS - MP_STOP_MS, MP_CHANNELS_MS);
	}
	if (m->may_run) {
		NEXT("stop bit to the modem, up to %u ms from its start", MP_STOP_MS);
		(void)qcom_smp2p_update(&m->p2p, m->stop_entry, 1, 1);
		ring(QCOM_IPCC_SIGNAL_SMP2P);
		while (m->ready && !(m->slave & (MP_STOP_ACK | MP_FATAL)) && ms_since(m->started) < MP_STOP_MS) {
			service(m);
			IOSleep(2);
		}
		m->acknowledged = (m->slave & MP_STOP_ACK) != 0;
		TELL("stop acknowledged %d (slave-kernel %#x) after %u ms", m->acknowledged, m->slave, ms_since(m->started));
		(void)qcom_smp2p_update(&m->p2p, m->stop_entry, 1, 0);
		ring(QCOM_IPCC_SIGNAL_SMP2P);
	}
	NEXT("pas %#x shutdown (SCM 2/6)", MP_PAS_MAIN);
	while ((err = pas_off(MP_PAS_MAIN)) && m->may_run && ms_since(m->started) + 100 < MP_OFF_MS) {
		IOSleep(100);
	}
	if (err == EIO && !m->may_run) {
		uint32_t size = 0;
		if (!item(MP_ITEM_IN, &size)) {
			WUJI_LOG("mpss: the modem was never let run: nothing to shut down\n");
			err = 0;
		}
	}
	if (err) {
		TELL("THE MODEM IS NOT SHUT DOWN: power the tablet off now");
		if (mp_run_ms) {
			TELL("POWER THE TABLET OFF: the votes, the SMMU and all memory stay as they are");
		}
	} else {
		TELL("the modem is off, %u ms after its start", ms_since(m->started));
	}
	return err;
}

/* =5 and up, the modem and its DTB image off: what it had running in the GSI. Not when it was never let loose on the IPA, and not when it went
 * without an answer: then nobody knows what the IPA is at, and it is left alone. */
static int
channels_stop(struct mp_run *m)
{
	if (!m->ipa.loose || !m->acknowledged) {
		if (m->ipa.loose) {
			TELL("the IPA is left alone: the modem ended without an answer to the stop");
		}
		return 0;
	}
	NEXT("the modem's channels 0 to 8 of the GSI stopped");         /* it waits, too: what is left is counted behind it */
	const uint32_t now = ms_since(m->started), end = mp_down_by - MP_VOTES_MS;
	const uint32_t limit = !mp_down_by || now + MP_CHANNELS_MS <= end ? MP_CHANNELS_MS :
	    now + MP_CHANNELS_LEAST_MS <= end ? end - now : MP_CHANNELS_LEAST_MS;
	const int err = wuji_ipa_stop_modem(limit);
	TELL("the modem's channels: %d, with %u ms at most", err, limit);
	return err;
}

/* ---- the steps ---- */

static bool
unused_by_xnu(uint64_t pa, uint64_t size)
{
	for (uint64_t at = pa; at < pa + size; at += PAGE_SIZE) {
		if (pmap_valid_address(at)) {
			WUJI_LOG("mpss: %#llx is XNU's memory: refused\n", at);
			return false;
		}
	}
	return true;
}

static int
pas_supported(uint32_t pas)
{
	struct scm_res r = {0, 0, 0, 0};
	NEXT("pas_is_supported(%#x) (SCM 2/7)", pas);
	pas_call(QCOM_SCM_PAS_IS_SUPPORTED, pas, &r);
	WUJI_LOG("mpss: pas_is_supported(%#x) -> a0 %#llx a1 %#llx\n", pas, r.a0, r.a1);
	return r.a0 ? EIO : r.a1 == 1 ? 0 : ENOTSUP;
}

static int
smem_open(void)
{
	uint32_t size = 0;
	NEXT("SMEM %#llx, read only", MP_SMEM_PA);
	if (!mp_window(&mp_smem, MP_SMEM_PA, MP_SMEM_SIZE)) {
		return ENOMEM;
	}
	mp_sm = (QcomSmem){(volatile uint8_t *)mp_smem, MP_SMEM_SIZE};
	const int rc = qcom_smem_partition(&mp_sm, QCOM_SMEM_HOST_APPS, MP_PID, &mp_part);
	WUJI_LOG("mpss: SMEM partition 0/%u: %d\n", MP_PID, rc);
	if (rc) {
		return ENXIO;
	}
	if (item(MP_ITEM_IN, &size)) {
		WUJI_LOG("mpss: item %u is there already: the modem has run since power-on, not started again\n", MP_ITEM_IN);
		return EALREADY;
	}
	return 0;
}

static int
smp2p_start(struct mp_run *m)
{
	NEXT("SMEM mutex %#llx, SMP2P item %u, doorbells of IPCC client %u", MP_MUTEX_PA, MP_ITEM_OUT, MP_IPCC_CLIENT);
	volatile uint8_t *out = mp_window(&mp_mutex, MP_MUTEX_PA, 0x1000) ? item_make(MP_ITEM_OUT, QCOM_SMP2P_ITEM_BYTES) : NULL;
	if (!out) {
		return ENOMEM;
	}
	qcom_smp2p_init_out(&m->p2p, (volatile uint32_t *)(volatile void *)out, 0, MP_PID);
	/* Up to =3 "ipa" is left out on purpose: the modem then waits with its IPA driver instead of touching an IPA nobody has set up.
	 * Later it is there with 0: not answered yet. Were it 3 from the start, the modem would touch the IPA at once (ios-hyper). */
	m->stop_entry = qcom_smp2p_add_entry(&m->p2p, kMasterKernel);
	m->ipa.entry = m->value > 3 ? qcom_smp2p_add_entry(&m->p2p, kIpa) : 0;
	m->held |= 1u << StSmp2p;
	wr32(mp_ipcc, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(MP_IPCC_CLIENT, QCOM_IPCC_SIGNAL_SMP2P));
	wr32(mp_ipcc, QCOM_IPCC_RECV_ENABLE, qcom_ipcc_id(MP_IPCC_CLIENT, QCOM_IPCC_SIGNAL_GLINK_QMP));
	return m->stop_entry < 0 || m->ipa.entry < 0 ? ENOSPC : 0;
}

static int
rmtfs_share(struct mp_run *m)
{
	if (m->value != 1) {             /* a warm boot may have left Android's modem files in it */
		NEXT("zeroes into the rmtfs buffer %#llx + %#llx", MP_RMTFS_PA, MP_RMTFS_SIZE);
		const vm_offset_t va = ml_io_map_unmappable((vm_offset_t)MP_RMTFS_PA, (vm_size_t)MP_RMTFS_SIZE, VM_WIMG_IO);
		if (!va) {
			return ENOMEM;
		}
		carve_store((volatile uint32_t *)va, NULL, 0, (uint32_t)MP_RMTFS_SIZE);
		settle();
		if (m->value >= 3) {
			m->shared = va;         /* not touched any more once the modem is stopped */
		} else {
			ml_io_unmap(va, (vm_size_t)MP_RMTFS_SIZE);
		}
	}
	return assign(MP_RMTFS_PA, MP_RMTFS_SIZE, true, true);
}

static int
step_up(void *ctx, unsigned step)
{
	struct mp_run *m = (struct mp_run *)ctx;
	int err = 0;

	if (told_to_stop(m)) {
		return ECANCELED;
	}
	switch (step) {
	case StFiles:
		err = image_open(kDtb, MP_DTB_PA, MP_DTB_SIZE, &m->dtb, &m->dtb_mdt, &m->dtb_bytes);
		err = err ? err : image_open(kMain, MP_MAIN_PA, MP_MAIN_SIZE, &m->main, &m->main_mdt, &m->main_bytes);
		return err;
	case StMemory:
		if (!unused_by_xnu(MP_DSM1_PA, MP_DSM1_SIZE) || !unused_by_xnu(MP_DSM2_PA, MP_DSM2_SIZE) ||
		    !unused_by_xnu(MP_MAIN_PA, MP_MAIN_SIZE) || !unused_by_xnu(MP_DTB_PA, MP_DTB_SIZE) ||
		    !unused_by_xnu(MP_RMTFS_PA, MP_RMTFS_SIZE) || !unused_by_xnu(MP_LOW_PA, MP_LOW_SIZE)) {
			return EPERM;
		}
		NEXT("first access to %#llx + %#x (call arguments below 4 GB)", MP_LOW_PA, MP_LOW_SIZE);
		return mp_window(&mp_low, MP_LOW_PA, MP_LOW_SIZE) ? 0 : ENOMEM;
	case StPas:
		err = pas_supported(MP_PAS_MAIN);
		return err ? err : pas_supported(MP_PAS_DTB);
	case StSmem:
		err = smem_open();
		if (!err && m->value > 3) {
			uint32_t size = 0;
			TELL("SMEM item %u: %s before the modem's start", IPA_SMEM_ITEM, item(IPA_SMEM_ITEM, &size) ? kThere : kMissing);
		}
		return err;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	case StFs:                      /* with little bandwidth voted the flash has been read wrong on a tablet like this one (OPPO, 0.5.1) */
		if (m->value == 2) {
			return 0;               /* its storage server says "no" */
		}
		NEXT("RPMh votes SH0, MC0 for reading");
		m->held |= 1u << step;          /* taken back in step_down(), whatever comes of it */
		err = bus_vote(m, true);
		return err ? err : fs_read(m);
#endif
	case StBus:
		/* SH1 is one enable bit (0x60000001 in NX patch 0342 too) and stays until the restart: what the boot stages voted is unknown. */
		NEXT("RPMh votes SH0, MC0, SH1");
		err = bus_vote(m, true);
		err = err ? err : bcm_vote(kSh1, 1);
		if (!err && m->value >= 3) {
			/* Its IPA with a clock and a way to memory, though nobody uses it: so ran the modem that only waited for our "ipa" entry
			 * (ios-hyper), and one that touches an IPA without a clock takes the machine with it (NX patch 0116). Until the restart. */
			NEXT("RPMh votes SN3, IP0");
			err = bcm_vote(kSn3, 0x400);
			err = err ? err : bcm_vote(kIp0, 1);
		}
		return err;
	case StRails:
		NEXT("RPMh votes cx.lvl, mss.lvl");
		m->held |= 1u << step;
		err = arc_vote(kCx, MP_CX_LEVEL);
		return err ? err : arc_vote(kMss, MP_MSS_LEVEL);
	case StLoadState:
		NEXT("AOSS QMP %#llx, IPCC %#llx", MP_QMP_PA, MP_IPCC_PA);
		if (!mp_window(&mp_qmp, MP_QMP_PA, 0x1000) || !mp_window(&mp_ipcc, MP_IPCC_PA, 0x1000)) {
			return ENOMEM;
		}
		m->held |= 1u << step;
		return qmp_send(kQmpOn);
	case StDsm1:
		err = assign(MP_DSM1_PA, MP_DSM1_SIZE, false, true);
		break;
	case StDsm2:
		err = assign(MP_DSM2_PA, MP_DSM2_SIZE, false, true);
		break;
	case StRmtfs:
		err = rmtfs_share(m);
		break;
	case StSmp2p:
		return smp2p_start(m);
	case StDtb:
		err = image_load(kDtb, MP_PAS_DTB, MP_DTB_PA, &m->dtb, m->dtb_mdt, m->dtb_bytes, MP_LOW_DTB);
		if (err) {
			return err;
		}
		m->held |= 1u << step;          /* before the call, as StStart */
		err = pas_auth(MP_PAS_DTB);
		m->dtb_may_run = err != EIO;
		return err;
	case StLoad:
		return image_load(kMain, MP_PAS_MAIN, MP_MAIN_PA, &m->main, m->main_mdt, m->main_bytes, MP_LOW_MAIN);
	case StStart:
		m->held |= 1u << step;          /* before the call: whatever it answers, the modem is then asked to be off */
		m->started = mach_absolute_time();
		err = pas_auth(MP_PAS_MAIN);
		m->auth_ok = !err;
		m->may_run = err != EIO;
		return err;
	case StWatch:
		if (m->value > 3) {
			wuji_ipa_with_modem();
		}
		return watch(m);
	}
	if (!err || err == ETIMEDOUT) {         /* an assignment never finished may have been done all the same */
		m->held |= 1u << step;
	}
	return err;
}

static int
step_down(void *ctx, unsigned step)
{
	struct mp_run *m = (struct mp_run *)ctx;
	int err = 0;

	if (!(m->held & 1u << step)) {
		return 0;
	}
	if (m->stuck) {
		WUJI_LOG("mpss: step %u stays as it is under the modem\n", step);
		return EBUSY;
	}
	/* =3, 2026-12-23: the tablet hung where the rmtfs buffer was taken back and zeroed after the modem had used it. Nothing else wants
	 * the three ranges (unused_by_xnu), and Android starts the modem as well when they were not given back. */
	if (m->value >= 3 && m->may_run && (step == StDsm1 || step == StDsm2 || step == StRmtfs)) {
		WUJI_LOG("mpss: step %u: its memory stays with the modem until the restart\n", step);
		return 0;
	}
	mp_stopping = m->started;               /* from here on the SCM calls keep to the time left */
	if (step != StStart) {                  /* that is cell_down()'s, once the interface knows */
		down_begins(m);
	}
	switch (step) {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	case StFs:
		if (m->fs_lost) {               /* the controller may still carry it out */
			WUJI_LOG("mpss: fs: A READ NEVER CAME BACK: SH0, MC0 stay voted, and no modem before a restart\n");
			err = EBUSY;
			break;
		}
		for (unsigned i = 0; i < MP_BUS_TRIES && bus_vote(m, false); i++) {
		}
		break;
#endif
	case StBus:
		(void)bus_vote(m, false);
		break;
	case StRails:                       /* cx.lvl is everybody's and stays, as in WujiSoccpStart.c; mss.lvl is the modem's own */
		NEXT("RPMh vote mss.lvl off");
		err = arc_vote(kMss, 0);
		break;
	case StLoadState:
		NEXT("AOSS load_state off");
		err = qmp_send(kQmpOff);
		break;
	case StDsm1:
		err = assign(MP_DSM1_PA, MP_DSM1_SIZE, false, false);
		break;
	case StDsm2:
		err = assign(MP_DSM2_PA, MP_DSM2_SIZE, false, false);
		break;
	case StRmtfs:
		err = assign(MP_RMTFS_PA, MP_RMTFS_SIZE, true, false);
		break;
	case StSmp2p:
		NEXT("doorbells of IPCC client %u off", MP_IPCC_CLIENT);
		wr32(mp_ipcc, QCOM_IPCC_RECV_DISABLE, qcom_ipcc_id(MP_IPCC_CLIENT, QCOM_IPCC_SIGNAL_SMP2P));
		wr32(mp_ipcc, QCOM_IPCC_RECV_DISABLE, qcom_ipcc_id(MP_IPCC_CLIENT, QCOM_IPCC_SIGNAL_GLINK_QMP));
		break;
	case StDtb:
		NEXT("pas %#x shutdown (SCM 2/6)", MP_PAS_DTB);
		err = pas_off(MP_PAS_DTB);
		if (err == EIO && !m->dtb_may_run) {
			WUJI_LOG("mpss: the DTB image was never let run: nothing to shut down\n");
			err = 0;
		}
		if (err && mp_run_ms) {
			TELL("POWER THE TABLET OFF: the modem's DTB image is not shut down");
		} else if (!err && (err = channels_stop(m))) {
			TELL("POWER THE TABLET OFF: the IPA still works for a modem that is off");
		}
		m->stuck = err != 0;
		break;
	case StStart:
		err = modem_stop(m);
		m->stuck = err != 0;
		if (!err && m->value > 3 && m->ready && !(m->slave & (MP_STOP_ACK | MP_FATAL))) {
			TELL("THE MODEM NEVER ANSWERED THE STOP: restart the tablet, the IPA is left alone");
			err = ETIMEDOUT;
		}
		break;
	}
	if (err) {
		WUJI_LOG("mpss: TAKING BACK STEP %u FAILED: %d\n", step, err);
	}
	return err;
}

/* May it run? Then *run is its own until run_through(). */
static int
run_enter(int value, struct mp_run **run)
{
	struct mp_run *m = *run = (struct mp_run *)IOMallocZero(sizeof(*m));

	lck_mtx_lock(&mp_lock);
	const int err = !m ? ENOMEM : value >= 3 && !MP_HAS_FS ? ENOTSUP : mp_restart ? ESHUTDOWN : wuji_sleep_holds() ? EBUSY : mpss_gate_enter(&mp_gate, value);
	if (!err) {
		m->cell.want = mp_want;
		m->cell.data_first = mp_data;
		m->cell.card_at = mp_want == CellWantAny ? 0 : mp_want;
		m->cell.gen = m->cell.step_gen = 1;
		m->cell.mapped = mp_want == CellWantAny;
		m->cell.step = cell_first(m);
		m->cell.card.primary = m->cell.card.primary_slot = 0xff;
		if (value == 7) {
			strlcpy(m->cell.apn, mp_apn[0] ? mp_apn : cell_homes[CellHomeUnicom].apn, sizeof(m->cell.apn));
		}
		m->value = value;
		mp_live |= value == 8;
		stage(m, StageStarting);
	}
	lck_mtx_unlock(&mp_lock);
	if (err) {
		WUJI_LOG("mpss: kern.wuji_mpss=%d refused: %d\n", value, err);
		if (m) {
			IOFree(m, sizeof(*m));
		}
	}
	return err;
}

/* All of it, and m is gone. *back: 0, or the first thing that could not be taken back. */
static int
run_through(struct mp_run *m, int *back)
{
	const int value = m->value;
	int undo = 0;

	mp_stopping = 0;
	mp_serving = value >= 3;
	mp_run_ms = value == 4 ? 12000 : value == 5 ? 30000 : value == 6 ? 150000 : value >= 7 ? MP_CELL_MS : 0;
	mp_began = mp_down_by = 0;
	mp_quiet = false;
	WUJI_LOG("mpss: BEGIN %d\n", value);
	/* =8: without its interface the modem is not started; and what that takes to load is no time of the modem's. */
	const int err = value == 8 && !NET_READY() ? ENXIO : value == 1 ? mpss_run(kChecks, sizeof(kChecks), step_up, step_down, m, &undo) :
	    mpss_run(kStart, sizeof(kStart), step_up, step_down, m, &undo);
	if (value != 1) {
		WUJI_LOG("mpss: authenticated %d, ready %d, IPCRTR packets in %u out %u lost %u, rmtfs opens %u others %u, answered %d\n",
		    m->auth_ok, m->ready, m->qrtr.rx_packets, m->qrtr.tx_packets, m->q_lost, m->opens, m->others, m->sent);
	}
	if (value >= 3) {
		qcom_tftp_free(&m->tftp);
		WUJI_LOG("mpss: services %u, lookups %u, locator %u, refused %u, bad packets %u\n", m->servers, m->lookups, m->locator,
		    m->refused, m->qrtr.rx_bad);
		WUJI_LOG("mpss: TFTP requests %u, the same again %u, without a line %u\n", m->tftp_requests, m->tftp_again, m->tftp_hidden);
	}
	if (value > 3) {
		WUJI_LOG("mpss: IPA set up %d, clock asked for %d, answered %d, SMEM item %d, INIT_DRIVER sent %d accepted %d, registered %d, "
		    "INIT_COMPLETE %d, uc loaded %u, requests %u, not supported %u, rules %u\n", m->ipa.ready, m->ipa.asked, m->ipa.answered,
		    m->ipa.item != 0, m->ipa.sent_at != 0, m->ipa.accepted, m->ipa.registered, m->ipa.complete, m->ipa.loaded, m->ipa.requests,
		    m->ipa.unknown, m->ipa.rules);
	}
	if (value == 8) {
		cell_counts(m);
	}
	if (value >= 7) {
		WUJI_LOG("mpss: cell: card %u wanted, %u used; slot 2 asked for %d, error %d; the physical slots last seen at logical %u and %u (0: not "
		    "looked); application asked for %d, error %d; the primary one: slot %u, number %u\n", m->cell.want, m->cell.card_at,
		    m->cell.switched, m->cell.switch_error, m->cell.logical[0], m->cell.logical[1], m->cell.provisioned, m->cell.provision_error,
		    m->cell.card.primary_slot, m->cell.card.primary);
		WUJI_LOG("mpss: cell: by way of low power %d, told to register %d, with an APN %d, session %d, pings %u, DNS %d\n", m->cell.lowered,
		    m->cell.again, m->cell.with_apn, m->cell.handle != 0, m->cell.pings, m->cell.back >> CELL_NAME & 1);
	}
	while (m->q_count) {
		queue_pop(m);
	}
	for (unsigned i = 0; i < MP_FILES; i++) {
		if (m->file[i].data) {
			WUJI_LOG("mpss: %s: opened %d, %u reads, %llu bytes, %u writes\n", kPaths[i] + MP_FS_PREFIX, m->file[i].opened,
			    m->file[i].reads, m->file[i].bytes, m->file[i].writes);
			wipe(m->file[i].data, m->file[i].size);
			wuji_audio_file_free(m->file[i].data, m->file[i].size);
		}
	}
	if (m->shared && !(value > 3 && m->stuck)) {
		ml_io_unmap(m->shared, (vm_size_t)MP_RMTFS_SIZE);
	}
	wuji_audio_file_free(m->main_mdt, m->main_bytes);
	wuji_audio_file_free(m->dtb_mdt, m->dtb_bytes);
	if (m->intents) {
		wipe(m->intents, MP_INTENT_SIZE * MP_INTENTS);  /* parts of messages the modem never finished */
		IOFreeData(m->intents, MP_INTENT_SIZE * MP_INTENTS);
	}
	stage(m, undo || (err && err != ECANCELED) ? StageFailed : StageOff);
	const bool stuck = m->stuck;
	wipe(m, sizeof(*m));
	IOFree(m, sizeof(*m));
	lck_mtx_lock(&mp_lock);
	mpss_gate_leave(&mp_gate, value, err, undo);
	mp_stuck |= stuck;
	lck_mtx_unlock(&mp_lock);
	TELL("END %d: result %d, taken back %d", value, err, undo);
	*back = undo;
	return err ? err : undo;
}

static int
run(int value)
{
	struct mp_run *m;
	int undo;
	const int err = run_enter(value, &m);
	return err ? err : run_through(m, &undo);
}

/* ---- =8 and =0 ---- */

static void
live_thread(void *arg, __unused wait_result_t why)
{
	mp_result = run_through((struct mp_run *)arg, &mp_undo);
	__atomic_store_n(&mp_over, true, __ATOMIC_RELEASE);
}

/* 0 once the modem and the IPA are ready, or what the thread has ended with before that. */
static int
live_start(void)
{
	struct mp_run *m;
	thread_t thread = NULL;
	const int err = run_enter(8, &m);
	if (err) {
		return err;
	}
	if (kernel_thread_start(live_thread, m, &thread) != KERN_SUCCESS) {
		WUJI_LOG("mpss: no thread for =8: restart the tablet for another try\n");
		stage(m, StageFailed);
		IOFree(m, sizeof(*m));
		lck_mtx_lock(&mp_lock);
		mpss_gate_leave(&mp_gate, 8, ENOMEM, 0);
		lck_mtx_unlock(&mp_lock);
		__atomic_store_n(&mp_over, true, __ATOMIC_RELEASE);
		return ENOMEM;
	}
	thread_deallocate(thread);
	while (!__atomic_load_n(&mp_up, __ATOMIC_ACQUIRE)) {
		if (__atomic_load_n(&mp_over, __ATOMIC_ACQUIRE)) {
			return mp_result;
		}
		IOSleep(20);
	}
	return 0;
}

/* =8 ended, its thread done: 0, or what could not be taken back; ETIMEDOUT: not within limit_ms, it goes on ending. 0 too without a =8;
 * EBUSY: another value is running. */
static int
live_stop(uint32_t limit_ms)
{
	const uint64_t t = mach_absolute_time();
	lck_mtx_lock(&mp_lock);
	const bool live = mp_live, busy = mp_gate.busy;
	if (live && !mp_told) {                 /* once, before mp_stop: it is read without the lock behind that */
		mp_told = t;
	}
	lck_mtx_unlock(&mp_lock);
	if (!live || __atomic_load_n(&mp_over, __ATOMIC_ACQUIRE)) {
		return busy ? EBUSY : 0;
	}
	__atomic_store_n(&mp_stop, true, __ATOMIC_RELEASE);
	while (!__atomic_load_n(&mp_over, __ATOMIC_ACQUIRE)) {
		if (ms_since(t) >= limit_ms) {
			return ETIMEDOUT;
		}
		IOSleep(20);
	}
	return mp_undo;
}

/* Before a restart, where it may sleep (patch 0091): the modem does not outlive the kernel. A restart that comes by twice waits
 * MP_RESET_MS in all. */
void
wuji_cell_reset(void)
{
	lck_mtx_lock(&mp_lock);
	mp_restart = mp_restart ? mp_restart : mach_absolute_time();
	const uint32_t gone = ms_since(mp_restart);
	lck_mtx_unlock(&mp_lock);
	if (gone < MP_RESET_MS && live_stop(MP_RESET_MS - gone) == ETIMEDOUT && !__atomic_load_n(&mp_over, __ATOMIC_ACQUIRE)) {
		WUJI_LOG("mpss: STILL STOPPING after %u ms: restarted all the same\n", MP_RESET_MS);
	} else if (__atomic_load_n(&mp_over, __ATOMIC_ACQUIRE) && mp_undo) {
		WUJI_LOG("mpss: NOT STOPPED (taken back %d): restarted all the same\n", mp_undo);
	}
}

/* kern.wuji_mpss=N, -N and 9, and the whole tablet's sleep (mp_park). 0: it is quiet, and will end by itself or when it is let go; EAGAIN: a dial or a
 * question is under way, nothing was touched; ECANCELED: let go before, or a round behind it has begun; ETIMEDOUT: not quiet in time, and on its way
 * back; EBUSY: not now, a round that is not one's own to let go, or the sleep is called off. A sleep may begin while the last round is on its way back,
 * for that takes a minute without a network. */
static int
park(int seconds, uint32_t limit)
{
	const bool wakes = seconds == MP_PARK_WAKE, lets = wakes || seconds == MP_PARK_LET, sleeps = seconds == MP_PARK_SLEEP;
	lck_mtx_lock(&mp_lock);
	const uint32_t was = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE), at = was & 15, round = ((was >> 16) + 1) & 0xffff;
	const int err = lets ? !was ? EINVAL : ((int)park_seen()[ParkSeconds] == MP_PARK_SLEEP) != wakes ? EBUSY : 0 :
	    !sleeps && wuji_sleep_holds() ? EBUSY : !__atomic_load_n(&mp_up, __ATOMIC_ACQUIRE) ||
	    __atomic_load_n(&mp_over, __ATOMIC_ACQUIRE) || __atomic_load_n(&mp_stop, __ATOMIC_ACQUIRE) ? ENXIO : at != ParkNone && at != ParkOver &&
	    !(sleeps && at == ParkBack && !__atomic_load_n(&mp_park.tied, __ATOMIC_ACQUIRE)) ? EBUSY : 0;
	if (lets && !err) {
		__atomic_store_n(&mp_park.let, was >> 16, __ATOMIC_RELEASE);
	} else if (!err) {
		__atomic_store_n(&mp_park.let, UINT32_MAX, __ATOMIC_RELEASE);
		__atomic_store_n(&mp_park.run, NULL, __ATOMIC_RELEASE);
		for (unsigned i = 0; i < ParkSeen; i++) {
			__atomic_store_n(&mp_park.seen[round & 1][i], i == ParkSeconds ? (uint32_t)seconds : 0, __ATOMIC_RELEASE);
		}
		__atomic_store_n(&mp_park.state, round << 16 | ParkBusy << 4 | ParkAsked, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&mp_lock);
	if (lets || err) {
		return err;
	}
	const uint64_t t = mach_absolute_time();
	for (;;) {
		const uint32_t is = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE);
		if (is >> 16 != round || (is & 15) > ParkQuiet || ((is & 15) == ParkQuiet && (!sleeps || __atomic_load_n(&mp_park.run, __ATOMIC_ACQUIRE)))) {
			return is >> 16 == round ? is >> 8 & 0xff : ECANCELED;
		}
		const bool off = sleeps && wuji_sleep_called_off();
		if (!off && (is & 15) == ParkAsked && ms_since(t) >= MP_PARK_MS) {
			(void)park_to(is, EAGAIN, is >> 4 & 15, ParkOver);
		} else if (off || ms_since(t) >= limit) {
			lck_mtx_lock(&mp_lock);
			if (__atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE) >> 16 == round) {
				__atomic_store_n(&mp_park.let, round, __ATOMIC_RELEASE);
			}
			lck_mtx_unlock(&mp_lock);
			return off ? EBUSY : ETIMEDOUT;
		}
		IOSleep(10);
	}
}

static int
mpss_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = 0;
	if (!req->newptr) {
		return EPERM;
	}
	const int err = SYSCTL_IN(req, &value, sizeof(value));
	return err ? err : value == 0 ? live_stop(UINT32_MAX) : value == 8 ? live_start() : value == MP_PARK_LET ||
	    (value >= 10 && value <= 3600) || (value >= -3600 && value <= -10) ? park(value, MP_PARK_WAIT_MS) : run(value);
}

/* kern.wuji_cell_apn: what =7 and =8 dial with should the network refuse the modem's own profile, for its APN or in =7 for whatever reason.
 * Kept until the restart, never printed; a =8 that waits for one takes it at once. */
static int
apn_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char apn[CELL_APN_MAX + 2] = {0};
	if (!req->newptr) {
		return EPERM;
	}
	if (req->newlen > CELL_APN_MAX + 1) {
		return EINVAL;
	}
	const int err = SYSCTL_IN(req, apn, req->newlen);
	const uint32_t n = (uint32_t)strnlen(apn, sizeof(apn));
	if (err || !cell_apn_ok(apn, n)) {
		return err ? err : EINVAL;
	}
	lck_mtx_lock(&mp_lock);
	memcpy(mp_apn, apn, sizeof(mp_apn));
	__atomic_fetch_add(&mp_apn_set, 1, __ATOMIC_RELAXED);
	lck_mtx_unlock(&mp_lock);
	WUJI_LOG("mpss: an APN of %u characters is kept for kern.wuji_mpss=7 and 8\n", n);
	return 0;
}

/* kern.wuji_cell_want: the card for the next =7 or =8: 1 the one in the tray, 2 the eSIM, 3 the tray's if there is one, else the eSIM. */
static int
want_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int want = 0;
	if (!req->newptr) {
		return EPERM;
	}
	const int err = SYSCTL_IN(req, &want, sizeof(want));
	if (err || want < CellWant1 || want > CellWantAny) {
		return err ? err : EINVAL;
	}
	lck_mtx_lock(&mp_lock);
	mp_want = (uint8_t)want;
	lck_mtx_unlock(&mp_lock);
	return 0;
}

/* kern.wuji_cell_data: 1, and so it is at first: the modem is told to put data before voice before it goes online; 0: it is not, to compare. For the
 * =8 to come; EBUSY once there has been one. */
static int
data_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int on = 0;
	if (!req->newptr) {
		return EPERM;
	}
	int err = SYSCTL_IN(req, &on, sizeof(on));
	if (err || on < 0 || on > 1) {
		return err ? err : EINVAL;
	}
	lck_mtx_lock(&mp_lock);
	if (mp_live) {
		err = EBUSY;
	} else {
		mp_data = on;
	}
	lck_mtx_unlock(&mp_lock);
	return err;
}

/* kern.wuji_cell: what =8 is at, for everybody; nobody is asked for it. Fixed words and numbers only.
 *   stage  off, starting, waiting, online, stopping, failed; once off again or failed, the tablet has to be restarted for another =8
 *   why    while it waits: none (on its way), nocard, slot (the card is there, the modem does not use its slot), locked (PIN, PUK or worse),
 *          nosignal, denied, roaming, nodial, apn (kern.wuji_cell_apn takes one)
 *   radio  5 UMTS, 8 LTE, 12 NR, 0 none or another; audio  1: the sound is up, has given up or is switched off
 *   slot1  none, card: the tray's; slot2  none, esim; use  the slot whose card is used, 0 not chosen yet
 *   net    where it was registered at the last look: none, home, domestic (another network of the card's own country), abroad, roaming (the modem
 *          says so, and a country is not told); the last two are not dialled in
 * and once it has been parked (mp_park) how the last time went: `seconds` as asked for, -1: the whole tablet slept, or was about to; `held_ms` how
 *   long it was quiet, `unmet` what kept it from being quiet last, `step` of WujiCellQmi.h's order */
static int
state_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	uint32_t s, park, seen[ParkSeen];
	char text[384];
	if (req->newptr) {
		return EPERM;
	}
	do {                                    /* all of one round */
		park = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE);
		s = __atomic_load_n(&mp_state, __ATOMIC_ACQUIRE);
		for (unsigned i = 0; i < ParkSeen; i++) {
			seen[i] = __atomic_load_n(&mp_park.seen[park >> 16 & 1][i], __ATOMIC_ACQUIRE);
		}
	} while (park != __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE));
	int n = snprintf(text, sizeof(text), kStateFmt, kStages[s & 15], kWhys[s >> 4 & 15], s >> 8 & 15, wuji_audio_settled(), s >> 12 & 1 ? kCard : kNoCard,
	    s >> 13 & 1 ? kEsim : kNoCard, s >> 14 & 3, kPlaces[s >> 16 & 7]);
	if (park) {
		snprintf(text + n, sizeof(text) - (size_t)n, kParkFmt, kParks[park & 15], park >> 16, (int)seen[ParkSeconds], park >> 8 & 0xff,
		    kUnmet[park >> 4 & 15], seen[ParkQuietMs], seen[ParkHeld], seen[ParkCame], seen[ParkFirst], seen[ParkAnswer], seen[ParkReg],
		    seen[ParkSession], seen[ParkTrip], seen[ParkStep]);
	}
	return SYSCTL_OUT(req, text, strlen(text) + 1);
}

/* ---- for WujiIpa.c ---- */

int
wuji_mpss_keep_off(void)
{
	lck_mtx_lock(&mp_lock);
	const int err = wuji_sleep_holds() ? EBUSY : mpss_gate_keep_off(&mp_gate);
	lck_mtx_unlock(&mp_lock);
	return err;
}

int
wuji_mpss_image(const char *base, uint32_t pas, uint64_t pa, uint64_t size, bool load)
{
	struct mpss_image *m = (struct mpss_image *)IOMallocZero(sizeof(*m));
	uint8_t *mdt = NULL;
	size_t bytes = 0;
	int err = m ? image_open(base, pa, size, m, &mdt, &bytes) : ENOMEM;
	if (!err && load) {
		if (!unused_by_xnu(pa, size) || !unused_by_xnu(MP_LOW_PA, MP_LOW_SIZE)) {
			err = EPERM;
		} else {
			mp_loading = mp_run_ms != 0;
			err = mp_window(&mp_low, MP_LOW_PA, MP_LOW_SIZE) ? image_load(base, pas, pa, m, mdt, bytes, MP_LOW_IPA) : ENOMEM;
			mp_loading = false;
		}
	}
	wuji_audio_file_free(mdt, bytes);
	if (m) {
		IOFree(m, sizeof(*m));
	}
	return err;
}

SYSCTL_DECL(_kern);
static struct sysctl_oid mpss_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kOidName,
	.oid_handler = mpss_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

static struct sysctl_oid apn_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_STRING | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kApnOidName,
	.oid_handler = apn_sysctl,
	.oid_fmt = kApnOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

static struct sysctl_oid want_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kWantOidName,
	.oid_handler = want_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

static struct sysctl_oid data_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_WR | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kDataOidName,
	.oid_handler = data_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

static struct sysctl_oid state_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kStateOidName,
	.oid_handler = state_sysctl,
	.oid_fmt = kApnOidFmt,
	.oid_descr = kEmpty,
	.oid_version = SYSCTL_OID_VERSION,
};

/* LegacyDisplayProbe.cpp, once: switched off, nothing is registered, mapped or started. */
void
wuji_mpss_init(void)
{
	uint32_t on = 0;
	const bool given = PE_parse_boot_argn(kBootArg, &on, sizeof(on));
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	if (!given || on) {
#else
	if (given && on == 1) {
#endif
		sysctl_register_oid(&mpss_oid);
		sysctl_register_oid(&apn_oid);
		sysctl_register_oid(&want_oid);
		sysctl_register_oid(&data_oid);
		sysctl_register_oid(&state_oid);
		WUJI_LOG("mpss: kern.wuji_mpss is there: 1 checks, 2 starts and stops the modem, 3 serves its files, "
		    "4 sets the IPA up beside it, 5 and 6 let it have the IPA, 30 s and 150 s, "
		    "7 dials and pings, 8 stays connected, 0 ends that; kern.wuji_cell says how 8 is\n");
	}
}

/* ---- the whole tablet's sleep (WujiSleep.cpp: its worker, and the last looks before the cores stop) ---- */
int wuji_mpss_sleep(uint32_t limit), wuji_mpss_woke(void);
void wuji_mpss_wake(void);
bool wuji_mpss_runs(void), wuji_mpss_idle(void), wuji_mpss_still(void);
uint64_t wuji_cell_bytes(void);

bool
wuji_mpss_runs(void)
{
	lck_mtx_lock(&mp_lock);
	const bool runs = mp_gate.busy;
	lck_mtx_unlock(&mp_lock);
	return runs;
}

/* As park(): 0: the modem is quiet and its thread stands still; ENOTSUP: no modem runs; ENXIO and EAGAIN: nothing was touched. */
int
wuji_mpss_sleep(uint32_t limit)
{
	return wuji_mpss_runs() ? park(MP_PARK_SLEEP, limit) : ENOTSUP;
}

/* The one way back, slept or not, as often as one likes. Waits for nothing. */
void
wuji_mpss_wake(void)
{
	(void)park(MP_PARK_WAKE, 0);
}

/* 1: its thread goes on, and sees to the network by itself; -1: the modem is gone; 0: not yet. */
int
wuji_mpss_woke(void)
{
	const uint32_t state = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE), at = state & 15;
	return at < ParkBack ? 0 : at == ParkOver && (state >> 8 & 0xff) == EIO ? -1 : 1;
}

/* No modem runs, none is left that could not be shut down, or it can be parked: also while that is under way for the sleep. */
bool
wuji_mpss_idle(void)
{
	lck_mtx_lock(&mp_lock);
	const uint32_t at = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE) & 15;
	const bool idle = !mp_gate.busy ? !mp_stuck : __atomic_load_n(&mp_up, __ATOMIC_ACQUIRE) && !__atomic_load_n(&mp_stop, __ATOMIC_ACQUIRE) &&
	    (at >= ParkAsked && at <= ParkQuiet ? (int)park_seen()[ParkSeconds] == MP_PARK_SLEEP : !__atomic_load_n(&mp_park.tied, __ATOMIC_ACQUIRE));
	lck_mtx_unlock(&mp_lock);
	return idle;
}

/* What wuji_mpss_sleep() has stopped still is, the modem has not written a word since, and nobody wants anything of it. Waits for nobody. */
bool
wuji_mpss_still(void)
{
	uint32_t slave = 0;
	lck_mtx_lock(&mp_lock);
	const uint32_t state = __atomic_load_n(&mp_park.state, __ATOMIC_ACQUIRE);
	const struct mp_run *const m = __atomic_load_n(&mp_park.run, __ATOMIC_ACQUIRE);
	const bool still = (state & 15) == ParkQuiet && __atomic_load_n(&mp_park.let, __ATOMIC_ACQUIRE) != state >> 16 && m &&
	    !__atomic_load_n(&mp_stop, __ATOMIC_ACQUIRE) && !park_lost(m, &slave) && slave == m->slave && park_word(m) == mp_park.word;
	lck_mtx_unlock(&mp_lock);
	return still;
}

/* Sent and received over the mobile network so far. */
uint64_t
wuji_cell_bytes(void)
{
	return __atomic_load_n(&mp_sent_bytes, __ATOMIC_RELAXED) + __atomic_load_n(&mp_received_bytes, __ATOMIC_RELAXED);
}
