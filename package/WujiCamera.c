/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji's two cameras, step 1: which regulator chip feeds them, and does the sensor answer? No camera clock controller, no power domain,
 * no CSI, no RPMh rail: only the regulator chip, two PMIC pins, one RPMh clock and two bit-banged I2C buses. Step 2, from =10 on, is
 * WujiCameraIsp.c.
 *
 * Boot-arg wuji-cam (macOS: unless =0; iPadOS: only =1) registers kern.wuji_cam (root writes); without it nothing here runs, and until it is written nothing is touched.
 *   =1  the regulator chip's identity, enables and voltages, read only                       reads back 10 + chip
 *   =2  the camera's voltages written and read back, outputs off; only after =1              reads back 20 + chip
 *   =3  power up in order, the sensor's identity read, power down; only after =1 and =2      reads back 0xd154
 *   =10 to =13  clocks, versions, color bars, one frame; each only after the one before      reads back 100 times itself
 *   =0  stops a run or a stream, tries again whatever an earlier way back could not put back reads back 0
 * Those are the front camera's. 100 more is the rear one's: =101 (also refuses if an output is on, and looks at the CSIPHY's supplies),
 * =102, =103 (0x38ee), =110, =111, =112, =113; the last two only with WUJI_CAM_L3I_SUBTYPE. Each camera has its own steps, and only the front
 * one's =13 does without =12; =0 is for whichever was on.
 * While a program streams (step 3, WujiCameraStream.c), all but =0 give EBUSY, 16.
 * chip: 1 WL2868C, 2 ET5907, 3 FAN53870. A failure reads back as -errno; -1000 - errno: something would not go back, only =0 is accepted;
 * -2000 - errno: the regulator is held off, until a restart, and =0 reads back so too. Every run ends with everything as it was found, read back.
 * Steps and log lines: docs/2026-12-23-camera-step1.md, -step2.md and 2026-12-24-rear-camera-step1.md of the port's workspace.
 *
 * Sources: wuji's Android devicetree; the sensor modules' power sequences and this tablet's regulator ranges (out/android-facts-4,
 * for the rear camera also out/android-facts-7); how the rear sensor is asked for its identity: Linux s5kjn1.c, the same family;
 * the open-drain I2C is UniXNU-OPPO 0.5.1 Opd2515Camera.cpp's (TlmmPin, BitBangI2c), with a bus that does not answer made an error.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <pexpert/pexpert.h>
#include "WujiLog.h"
#include "WujiSleep.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiCameraCore.h"
#include "WujiCameraIsp.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern int wuji_spmi_read8(uint32_t ppid, uint8_t reg, uint8_t *value);    /* ButtonProbe.cpp, boot-arg buttons=1 */
extern int wuji_spmi_write8(uint32_t ppid, uint8_t reg, uint8_t value);
void wuji_camera_init(void);

#define CAM_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
CAM_STR(kBootArg, "wuji-cam");
CAM_STR(kMclk, "C11A_E0");       /* 19.2 MHz, for both: wuji DT cam-sensor0 and 1 clocks <rpmhcc 0x11>; whose pin gives it out is another matter */
CAM_STR(kOidName, "wuji_cam");
CAM_STR(kOidFmt, "I");
CAM_STR(kOidText, "Cameras: 1 regulator chip, 2 voltages, 3 sensor identity, 10 clocks, 11 versions, 12 color bars, 13 one frame, 0 off; 100 more: the rear one");

#define UP_MS          2000u     /* power on: no further step after this, so that the way down ends within 3 s */

/* ---- state: what is saved here is still to be put back ---- */
/* One place for each pin of either camera: what is mapped or saved for one is never taken for the other's. */
enum { LdoSda, LdoScl, SenSda, SenScl, RearSda, RearScl, Pins };
static const uint8_t pin_gpio[Pins] = {28, 29, 115, 116, 109, 110};
struct cam_pin {
	vm_offset_t va;
	uint32_t ctl, io;
	bool saved;
};

/* PMIC GPIO registers, in the order a pin is set up; the way back is the other way round. Names: Linux pinctrl-spmi-gpio.c. */
enum { RegVin, RegPull, RegDrive, RegSource, RegMode, RegEnable, PmicRegs };
static const uint8_t pmic_reg[PmicRegs] = {0x41, 0x42, 0x45, 0x44, 0x40, 0x46};
enum { PmLdoEnable, PmReset, PmMclk, PmRearReset, PmRearMclk, PmicPins };
/* PMH0110 SID 6 GPIO 9, SID 8 GPIO 12; PMK8850 GPIO 8; the rear camera's: PMH0110 SID 8 GPIO 11, PMK8850 GPIO 1 */
static const uint16_t pmic_ppid[PmicPins] = {0x690, 0x893, 0x0bf, 0x892, 0x0b8};
struct cam_pmic {
	uint8_t reg[PmicRegs];
	bool saved;
};
#define SOURCE_LOW   0x00u
#define SOURCE_HIGH  0x80u
#define SOURCE_FUNC2 0x03u

/* What the cameras do not share; the rails are in WujiCameraCore.h. */
static const struct cam_side {
	uint8_t sda, reset, mclk;          /* of pin_gpio[], scl is the next one; of pmic_ppid[] */
	uint8_t addr;                      /* the module's >> 1; other devices share the bus, so no other address is tried */
	uint16_t id_reg, id;               /* two bytes from there */
	uint8_t reset_ms, clock_ms, stop_ms;       /* after the reset's release, the clock's start and its end */
} side[CamLenses] = {
	/* clock_ms: 1 ms, and 10 ms more as UniXNU-OPPO */
	[CamFront] = {SenSda, PmReset, PmMclk, 0x36, 0x3107, 0xd154, 4, 11, 1},
	/* as Android's log has it: 19.25 ms from the clock to the first transfer, 10 ms from its end to the reset */
	[CamRear]  = {RearSda, PmRearReset, PmRearMclk, 0x56, 0x0000, 0x38ee, 1, 20, 10},
};

_Static_assert(SenScl == SenSda + 1 && RearScl == RearSda + 1 && LdoScl == LdoSda + 1, "scl is the pin after sda");

static struct {
	struct cam_pin pin[Pins];
	struct cam_pmic pmic[PmicPins];
	unsigned lens;                     /* of this run, and until everything of it is back */
	bool known;                        /* the sensor has said who it is, since this power up: without that nothing is written to it */
	uint8_t enable, volt[CAM_LDOS];    /* the regulator's, when ldo_saved */
	uint8_t ours, volts, others;       /* its outputs we have switched on, those with a voltage of ours; those seen on or changed by somebody else */
	bool ldo_saved, clock_on;
	bool cut;                          /* its enable pin was pulled low to get the power off: only a restart brings it back */
	unsigned chip;                     /* the one =1 found, for the rest of this boot */
	/* the highest step that passed with every one below it: 1 to 3, then 4 to 7 for =10 to =13. The front one's =13 does without =12: the
	 * test generator sends no packet on the tablet, nor on another SM8850, where the sensor alone then worked. */
	int passed[CamLenses];
	bool stream;                       /* the run is a stream: no pause for the log, and more reasons to end */
	uint32_t ons[CamRails + 1], offs[CamRails + 1];     /* the rails and the sensor's clock, since the boot */
	int result;                        /* what kern.wuji_cam reads as */
	uint64_t power_at;                 /* when the first rail went on, 0: off */
} cam;
static int cam_stop;                       /* how many =0 are waiting */
LCK_GRP_DECLARE(cam_grp, "wuji_cam");
LCK_MTX_DECLARE(cam_lock, &cam_grp);       /* held for a whole run */

#define CAM_NEXT(format, ...) WUJI_LOG("wuji cam: next: " format "\n", ##__VA_ARGS__)

/* Before the first access to a region that may hang the bus: the disk log flushes about once a second. Never with power on. */
static void
first_access(void)
{
	if (!cam.stream) {
		IOSleep(1200);
	}
}

static uint32_t
ms_since(uint64_t t)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time() - t, &ns);
	return (uint32_t)(ns / 1000000);
}

bool
wuji_cam_off_asked(void)
{
	return __atomic_load_n(&cam_stop, __ATOMIC_ACQUIRE) != 0;
}

static int
go_on(void)
{
	if ((cam.stream && wuji_cam_stream_go_on()) || wuji_cam_off_asked()) {     /* the stream notes the reason */
		return ECANCELED;
	}
	return cam.power_at && ms_since(cam.power_at) > UP_MS ? ETIMEDOUT : 0;
}

/* ---- TLMM pins ---- */
#ifdef WUJI_CAM_HOST_TEST
uint32_t cam_host_rd(unsigned pin, uint32_t off);
void cam_host_wr(unsigned pin, uint32_t off, uint32_t v);
#define pin_rd cam_host_rd
#define pin_wr cam_host_wr
#else
static uint32_t
pin_rd(unsigned pin, uint32_t off)
{
	const uint32_t v = *(volatile uint32_t *)(cam.pin[pin].va + off);
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}

static void
pin_wr(unsigned pin, uint32_t off, uint32_t v)
{
	__asm__ volatile ("dsb st" ::: "memory");
	*(volatile uint32_t *)(cam.pin[pin].va + off) = v;
	__asm__ volatile ("dsb sy" ::: "memory");
}
#endif

static int
pin_save(unsigned pin)
{
	struct cam_pin *p = &cam.pin[pin];
	CAM_NEXT("read GPIO %u", pin_gpio[pin]);
	if (!p->va) {
		p->va = ml_io_map((vm_offset_t)(0x0f100000u + 0x1000u * pin_gpio[pin]), 0x1000);
		if (!p->va) {
			return ENOMEM;
		}
		first_access();
	}
	p->ctl = pin_rd(pin, 0);
	p->io = pin_rd(pin, 4);
	WUJI_LOG("wuji cam: GPIO %u: control %#x, in/out %#x\n", pin_gpio[pin], p->ctl, p->io);
	p->saved = p->ctl != 0xffffffffu;
	return p->saved ? 0 : ENXIO;
}

/* A GPIO with pull-up and 2 mA, driven low or left alone; an eGPIO is claimed for the TLMM, as pinctrl-msm does. */
static uint32_t
pin_control(unsigned pin, bool low)
{
	const uint32_t was = cam.pin[pin].ctl;
	return (was & ~0x3ffu) | 3u | (low ? 0x200u : 0) | (was & 0x800u ? 0x1000u : 0);
}

static void
pin_low(unsigned pin)
{
	pin_wr(pin, 0, pin_control(pin, true));
}

static void
pin_release(unsigned pin)
{
	pin_wr(pin, 0, pin_control(pin, false));
}

static bool
pin_is_high(unsigned pin)
{
	return pin_rd(pin, 4) & 1u;
}

static int
pin_restore(unsigned pin)
{
	struct cam_pin *p = &cam.pin[pin];
	if (!p->saved) {
		return 0;
	}
	CAM_NEXT("GPIO %u as it was", pin_gpio[pin]);
	pin_wr(pin, 4, p->io & 2u);
	pin_wr(pin, 0, p->ctl);
	const uint32_t ctl = pin_rd(pin, 0), io = pin_rd(pin, 4);
	if (ctl != p->ctl || ((io ^ p->io) & 2u)) {
		WUJI_LOG("wuji cam: GPIO %u NOT RESTORED: control %#x, was %#x; in/out %#x, was %#x\n", pin_gpio[pin], ctl, p->ctl, io, p->io);
		return EIO;
	}
	p->saved = false;
	return 0;
}

/* ---- I2C on two pins, about 100 kHz; sda is the bus, scl the pin after it ---- */
#define I2C_HALF() IODelay(3)

static bool
scl_release(unsigned sda)
{
	pin_release(sda + 1);
	for (unsigned t = 0; t < 40 && !pin_is_high(sda + 1); t++) {
		IODelay(3);
	}
	I2C_HALF();
	return pin_is_high(sda + 1);
}

static void
scl_low(unsigned sda)
{
	pin_low(sda + 1);
	I2C_HALF();
}

static void
i2c_stop(unsigned sda)
{
	pin_low(sda);
	I2C_HALF();
	(void)scl_release(sda);
	pin_release(sda);
	I2C_HALF();
}

/* One bit out and the line's state while the clock is high: a 1 is the released line, so this reads too. -1: the clock is held low. */
static int
i2c_bit(unsigned sda, bool high)
{
	if (high) {
		pin_release(sda);
	} else {
		pin_low(sda);
	}
	I2C_HALF();
	const int v = scl_release(sda) ? pin_is_high(sda) : -1;
	scl_low(sda);
	return v;
}

static bool
i2c_send(unsigned sda, uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		if (i2c_bit(sda, (byte >> bit) & 1) < 0) {
			return false;
		}
	}
	return i2c_bit(sda, true) == 0;    /* acknowledged */
}

static void
i2c_start(unsigned sda)
{
	pin_release(sda);
	I2C_HALF();
	(void)scl_release(sda);
	pin_low(sda);
	I2C_HALF();
	scl_low(sda);
}

/* out to addr, then, after a repeated start, in from it. */
static int
i2c_transfer(unsigned sda, uint8_t addr, const uint8_t *out, unsigned outs, uint8_t *in, unsigned ins)
{
	i2c_start(sda);
	bool ok = i2c_send(sda, (uint8_t)(addr << 1));
	for (unsigned i = 0; ok && i < outs; i++) {
		ok = i2c_send(sda, out[i]);
	}
	if (ok && ins) {
		i2c_start(sda);
		ok = i2c_send(sda, (uint8_t)(addr << 1 | 1));
	}
	for (unsigned i = 0; ok && i < ins; i++) {
		uint8_t byte = 0;
		for (unsigned bit = 0; ok && bit < 8; bit++) {
			const int v = i2c_bit(sda, true);
			ok = v >= 0;
			byte = (uint8_t)(byte << 1 | (v > 0));
		}
		ok = ok && i2c_bit(sda, i + 1 == ins) >= 0;    /* the last byte is not acknowledged */
		in[i] = byte;
	}
	i2c_stop(sda);
	return ok ? 0 : EIO;
}

static int
i2c_open(unsigned sda)
{
	CAM_NEXT("I2C on GPIO %u and %u", pin_gpio[sda], pin_gpio[sda + 1]);
	for (unsigned pin = sda; pin <= sda + 1; pin++) {
		pin_release(pin);          /* before the output value: the pin may be an output */
		pin_wr(pin, 4, 0);
		if (pin_rd(pin, 0) != pin_control(pin, false)) {
			WUJI_LOG("wuji cam: GPIO %u does not take our setting: %#x\n", pin_gpio[pin], pin_rd(pin, 0));
			return EPERM;
		}
	}
	I2C_HALF();
	if (!pin_is_high(sda)) {           /* a device left in the middle of a byte */
		for (unsigned i = 0; i < 9 && !pin_is_high(sda); i++) {
			scl_low(sda);
			(void)scl_release(sda);
		}
		i2c_stop(sda);
	}
	if (!pin_is_high(sda) || !pin_is_high(sda + 1)) {
		WUJI_LOG("wuji cam: I2C held low: data %d, clock %d\n", pin_is_high(sda), pin_is_high(sda + 1));
		return EIO;
	}
	return 0;
}

/* ---- PMIC pins ---- */
/* All of it twice the same (boot 53 misread one): it is written back later as what was there, and says who holds the regulator's enable pin up. */
static int
pmic_read(unsigned pin, uint8_t reg[PmicRegs])
{
	uint8_t was[PmicRegs] = {0};
	for (unsigned t = 0; t < 4; t++) {
		for (unsigned i = 0; i < PmicRegs; i++) {
			const int err = wuji_spmi_read8(pmic_ppid[pin], pmic_reg[i], &reg[i]);
			if (err) {
				WUJI_LOG("wuji cam: PMIC pin %#x: read %#x -> %d\n", pmic_ppid[pin], pmic_reg[i], err);
				return EIO;
			}
		}
		if (t && !memcmp(was, reg, sizeof(was))) {
			return 0;
		}
		memcpy(was, reg, sizeof(was));
	}
	WUJI_LOG("wuji cam: PMIC pin %#x never reads twice the same\n", pmic_ppid[pin]);
	return EIO;
}

static bool
pmic_drives(const uint8_t reg[PmicRegs], uint8_t source)
{
	const uint8_t mode = reg[RegMode] & 3u;
	return (reg[RegEnable] & 0x80u) && (mode == 1 || mode == 2) && (reg[RegSource] & 0x8fu) == source;
}

/* Reads and logs a pin; anything that is not a GPIO with the registers above is refused. */
static int
pmic_look(unsigned pin, uint8_t reg[PmicRegs])
{
	uint8_t type = 0, subtype = 0;
	const uint32_t ppid = pmic_ppid[pin];
	for (unsigned n = 1; wuji_spmi_read8(ppid, 0x04, &type) || wuji_spmi_read8(ppid, 0x05, &subtype) || type != 0x10 || subtype < 0x10 ||
	    subtype > 0x15; n++) {
		WUJI_LOG("wuji cam: PMIC pin %#x: type %#x/%#x is not a pin we know\n", ppid, type, subtype);
		if (n == 3) {                   /* boot 53: 0x10/0 once, and right a minute later */
			return ENXIO;
		}
		IOSleep(1);
	}
	const int err = pmic_read(pin, reg);
	if (!err) {
		WUJI_LOG("wuji cam: PMIC pin %#x: type %#x/%#x power %#x pull %#x drive %#x source %#x mode %#x enable %#x\n", ppid, type,
		    subtype, reg[RegVin], reg[RegPull], reg[RegDrive], reg[RegSource], reg[RegMode], reg[RegEnable]);
	}
	return err;
}

static int
pmic_write(unsigned pin, unsigned i, uint8_t value)
{
	const int err = wuji_spmi_write8(pmic_ppid[pin], pmic_reg[i], value);
	if (err) {    /* -3: the PMIC arbiter says another processor owns this pin */
		WUJI_LOG("wuji cam: PMIC pin %#x: write %#x=%#x -> %d%s\n", pmic_ppid[pin], pmic_reg[i], value, err, err == -3 ? " (not ours)" : "");
		return err == -3 ? EPERM : EIO;
	}
	return 0;
}

/* The pin as a push output of source, saved before the first time. Power source and drive strength as the devicetree's. */
static int
pmic_output(unsigned pin, uint8_t source)
{
	struct cam_pmic *p = &cam.pmic[pin];
	CAM_NEXT("PMIC pin %#x output %#x", pmic_ppid[pin], source);
	if (!p->saved) {
		const int err = pmic_read(pin, p->reg);
		if (err) {
			return err;
		}
		if (pin == PmLdoEnable && pmic_drives(p->reg, SOURCE_HIGH)) {     /* raised by somebody else since the first look: saved is for our own doing */
			WUJI_LOG("wuji cam: PMIC pin %#x is high by now, and not by us\n", pmic_ppid[pin]);
			return EBUSY;
		}
		p->saved = true;
	}
	const uint8_t drive = pin == PmMclk || pin == PmRearMclk ? p->reg[RegDrive] : (uint8_t)((p->reg[RegDrive] & ~3u) | 2u);
	const uint8_t want[PmicRegs] = {pin == PmLdoEnable, 5 /* no pull */, drive, source, 1, 0x80};
	uint8_t now[PmicRegs];
	for (unsigned i = 0; i < PmicRegs; i++) {
		const int err = pmic_write(pin, i, want[i]);
		if (err) {
			return err;
		}
	}
	const int err = pmic_read(pin, now);
	if (!err && memcmp(now, want, sizeof(now))) {
		WUJI_LOG("wuji cam: PMIC pin %#x: power %#x pull %#x drive %#x source %#x mode %#x enable %#x is not what was written\n",
		    pmic_ppid[pin], now[RegVin], now[RegPull], now[RegDrive], now[RegSource], now[RegMode], now[RegEnable]);
		return EIO;
	}
	return err;
}

static int
pmic_restore(unsigned pin)
{
	struct cam_pmic *p = &cam.pmic[pin];
	uint8_t now[PmicRegs];
	if (!p->saved) {
		return 0;
	}
	CAM_NEXT("PMIC pin %#x as it was", pmic_ppid[pin]);
	int err = pmic_read(pin, now);
	for (unsigned i = PmicRegs; !err && i-- > 0;) {
		if (now[i] != p->reg[i]) {     /* nothing to write where another owner refused us */
			err = pmic_write(pin, i, p->reg[i]);
		}
	}
	if (!err) {
		err = pmic_read(pin, now);
	}
	if (err || memcmp(now, p->reg, sizeof(now))) {
		WUJI_LOG("wuji cam: PMIC pin %#x NOT RESTORED\n", pmic_ppid[pin]);
		return err ? err : EIO;
	}
	p->saved = false;
	return 0;
}

/* ---- the regulator chip ---- */
/* A register read twice in a row the same, -1: no such answer. Nothing of this chip counts that was read once: one misread bit makes somebody else's
 * output look off, or ours, or is written back as the voltage that was there. */
static int
ldo_steady(unsigned chip, uint8_t reg)
{
	uint8_t now[2];
	for (unsigned t = 0; t < 3; t++) {
		for (unsigned i = 0; i < 2; i++) {
			if (i2c_transfer(LdoSda, cam_chips[chip].addr, &reg, 1, &now[i], 1)) {
				return -1;
			}
		}
		if (now[0] == now[1]) {
			return now[0];
		}
		WUJI_LOG("wuji cam: regulator %#x reads %#x, then %#x\n", reg, now[0], now[1]);
	}
	return -1;
}

static int
ldo_send(uint8_t reg, uint8_t value)
{
	const uint8_t out[2] = {reg, value};
	CAM_NEXT("regulator %#x=%#x", reg, value);
	return i2c_transfer(LdoSda, cam_chips[cam.chip].addr, out, 2, NULL, 0);
}

/* Written and read back. */
static int
ldo_write(uint8_t reg, uint8_t value)
{
	const int err = ldo_send(reg, value), now = err ? -1 : ldo_steady(cam.chip, reg);
	if (now != value) {
		WUJI_LOG("wuji cam: regulator %#x=%#x: read back %#x, %d\n", reg, value, now, err);
		return EIO;
	}
	return 0;
}

/* What is on; -1: no answer. *err: the chip is not as we left it, with our outputs and nobody else's on, and a voltage of ours for this rail. One that
 * has reset itself has other voltages by now, and its master enable on all the same. The enables are read last: a write comes next. */
static int
chip_now(unsigned rail, int *err)
{
	const struct cam_chip *c = &cam_chips[cam.chip];
	const struct cam_rail *r = &cam_lenses[cam.lens].rail[rail];
	const uint8_t want = cam.enable | cam.ours;
	const int code = ldo_steady(cam.chip, (uint8_t)(c->volt + r->ldo)), now = code < 0 ? -1 : ldo_steady(cam.chip, c->enable);
	if (now < 0) {
		*err = EIO;
		return -1;
	}
	cam.others |= (uint8_t)(now & CAM_LDO_BITS & ~want);
	if (now != want || code != r->code[cam.chip]) {
		WUJI_LOG("wuji cam: THE REGULATOR HAS CHANGED: enables %#x, not %#x; ldo_%u %#x, not %#x\n", now, want, r->ldo + 1, code, r->code[cam.chip]);
		*err = EIO;
	}
	return now;
}

/* The next of this camera's outputs. */
static int
rail_on(unsigned rail)
{
	int err = 0;
	(void)chip_now(rail, &err);
	if (!err) {
		cam.ours |= (uint8_t)(1u << cam_lenses[cam.lens].rail[rail].ldo);     /* before the write: one that got no answer may have gone through */
		err = ldo_send(cam_chips[cam.chip].enable, cam.enable | cam.ours);     /* read back by the look, with the voltage first */
	}
	if (!err) {
		(void)chip_now(rail, &err);
	}
	return err;
}

/* The only place that sets a voltage of our own. */
static int
rail_voltage(unsigned rail)
{
	const struct cam_rail *r = &cam_lenses[cam.lens].rail[rail];
	const unsigned ldo = r->ldo;
	const int mv = cam_mv(cam.chip, ldo, r->code[cam.chip]);
	if (mv > r->max_mv) {
		WUJI_LOG("wuji cam: %d mV is above the limit of ldo_%u\n", mv, ldo + 1);
		return ERANGE;
	}
	const int now = ldo_steady(cam.chip, cam_chips[cam.chip].enable);
	if (now != cam.enable) {     /* somebody has come since the first look, maybe for this very output */
		WUJI_LOG("wuji cam: enables %#x, not %#x: no voltage is set\n", now, cam.enable);
		return now < 0 ? EIO : EBUSY;
	}
	WUJI_LOG("wuji cam: ldo_%u to %d mV\n", ldo + 1, mv);
	cam.volts |= (uint8_t)(1u << ldo);
	return ldo_write((uint8_t)(cam_chips[cam.chip].volt + ldo), r->code[cam.chip]);
}

static unsigned
chip_find(int got[CamChips])
{
	for (unsigned i = CamNone; i < CamChips; i++) {
		got[i] = i == CamNone ? -1 : ldo_steady(i, cam_chips[i].id_reg);
	}
	return cam_identify(got);
}

/* Which of the outputs in on are above a camera's limit; 0 too if nobody can say. For the log all of them, as they are now. */
static uint8_t
chip_too_high(unsigned chip, uint8_t on)
{
	uint8_t volt[CAM_LDOS] = {0};
	if (!on) {
		return 0;
	}
	for (unsigned i = 0; i < CAM_LDOS; i++) {
		if (on & (1u << i)) {
			const int code = ldo_steady(chip, (uint8_t)(cam_chips[chip].volt + i));
			volt[i] = (uint8_t)MAX(code, 0);
			if (code < 0) {
				WUJI_LOG("wuji cam: still on: ldo_%u, ITS VOLTAGE DOES NOT READ\n", i + 1);
			} else {
				WUJI_LOG("wuji cam: still on: ldo_%u %#x = %d mV\n", i + 1, code, cam_mv(chip, i, volt[i]));
			}
		}
	}
	const int now = ldo_steady(chip, cam_chips[chip].enable);
	const uint8_t bad = now < 0 ? 0 : cam_too_high(chip, (uint8_t)now & on, volt);
	WUJI_LOG("wuji cam: enables %#x%s\n", now, bad ? ", ABOVE THE LIMIT" : now < 0 ? ": THEY DO NOT READ" : "");
	return bad;
}

/* At once, whoever it is: a camera's sensor is on that output. Only where we have raised the pin. */
static void
chip_off(void)
{
	for (unsigned t = 0; cam.pmic[PmLdoEnable].saved && t < 3; t++) {
		(void)pmic_restore(PmLdoEnable);
	}
}

/* The chip's enable pin as it was. Where we have raised it (saved), it goes low only with none of the seven outputs on, as they would all go along,
 * or with one of a camera's above its limit. */
static int
chip_release(void)
{
	uint8_t reg[PmicRegs];
	int got[CamChips], err = cam.pmic[PmLdoEnable].saved ? pmic_read(PmLdoEnable, reg) : 0;
	if (!err && cam.pmic[PmLdoEnable].saved && pmic_drives(reg, SOURCE_HIGH)) {
		const unsigned chip = chip_find(got);
		const int now = chip == CamNone ? -1 : ldo_steady(chip, cam_chips[chip].enable);
		if (now >= 0 && chip_too_high(chip, (uint8_t)now & CAM_LDO_BITS)) {
			chip_off();
			return ERANGE;
		}
		if (now < 0 || now & CAM_LDO_BITS) {
			WUJI_LOG("wuji cam: the regulator's enable pin stays high: %s (%d)\n", now < 0 ? "the chip does not answer" : "SOMEBODY ELSE USES IT", now);
			return EBUSY;
		}
	}
	return err ? err : pmic_restore(PmLdoEnable);
}

/* Which chip, and what it does right now. An output of either camera that is on above its limit is an error. */
static int
ldo_look(unsigned *chip, uint8_t *enable, uint8_t volt[CAM_LDOS])
{
	int got[CamChips];
	CAM_NEXT("read the regulator at 0x2f and 0x35: identity, enables, voltages");
	*chip = chip_find(got);
	int err = *chip == CamNone ? ENODEV : 0;
	if (!err) {
		const int now = ldo_steady(*chip, cam_chips[*chip].enable);
		err = now < 0 ? EIO : 0;
		*enable = (uint8_t)now;
	}
	for (unsigned i = 0; !err && i < CAM_LDOS; i++) {
		const int code = ldo_steady(*chip, (uint8_t)(cam_chips[*chip].volt + i));
		err = code < 0 ? EIO : 0;
		volt[i] = (uint8_t)code;
	}
	const uint8_t bad = err ? 0 : cam_too_high(*chip, *enable, volt);
	if (bad) {
		chip_off();
	}
	WUJI_LOG("wuji cam: regulator: 0x2f[0]=%d 0x35[0]=%d 0x35[1]=%d (-1: no answer) -> chip %u, %d\n", got[CamWL2868C], got[CamET5907],
	    got[CamFAN53870], *chip, err);
	for (unsigned i = 0; !err && i < CAM_LDOS; i++) {
		WUJI_LOG("wuji cam: ldo_%u %s %#x = %d mV%s\n", i + 1, *enable & (1u << i) ? "on " : "off", volt[i], cam_mv(*chip, i, volt[i]),
		    bad & (1u << i) ? " ABOVE THE LIMIT" : "");
	}
	return bad ? ERANGE : err;
}

/* ---- the way back: everything still marked, in the reverse order; what fails stays marked for =0 ---- */
static void
power_is_off(void)
{
	for (unsigned rail = 0; rail < CamRails; rail++) {
		cam.offs[rail] += cam.ons[rail] != cam.offs[rail];
	}
	if (cam.power_at) {
		WUJI_LOG("wuji cam: power off, %u ms after the first rail\n", ms_since(cam.power_at));
		cam.power_at = 0;
	}
}

/* Ours off and our voltages back, nobody else's. The first error stays, whatever a second try can still put right. */
static int
ldo_restore(void)
{
	const struct cam_chip *c = &cam_chips[cam.chip];
	const struct cam_lens *lens = &cam_lenses[cam.lens];
	int err = i2c_open(LdoSda), e = 0;
	uint8_t rails = 0, value = 0;
	bool same = true;
	/* The last one on goes first, and the next one after six reads, 1.5 ms at least; all at once if the chip is not as we left it. */
	for (unsigned rail = lens->rails; rail-- > 0;) {
		const uint8_t bit = (uint8_t)(1u << lens->rail[rail].ldo);
		rails |= bit;
		if (!(cam.ours & bit)) {
			continue;
		}
		for (unsigned t = 0; cam.ours & bit && t < 9; t++) {     /* more than for the rest: it is the power */
			const int now = chip_now(rail, &err);
			const uint8_t off = err ? cam.ours : bit;
			if (now >= 0 && (!(now & off) || !ldo_write(c->enable, (uint8_t)(now & ~off)))) {
				cam.ours &= (uint8_t)~off;
			} else {
				err = EIO;
			}
		}
	}
	for (unsigned rail = lens->rails; rail-- > 0;) {
		const unsigned ldo = lens->rail[rail].ldo;
		const uint8_t bit = (uint8_t)(1u << ldo);
		for (unsigned t = 0; cam.volts & bit && t < 3; t++) {     /* the old values know no limit: only into an output seen to be off */
			const int now = chip_now(rail, &err);
			if (now >= 0 && !(now & bit) && !ldo_write((uint8_t)(c->volt + ldo), cam.volt[ldo])) {
				cam.volts &= (uint8_t)~bit;
			} else {
				err = EIO;
			}
		}
	}
	/* The whole chip as it was before us, now, while it can still be read: its enable pin comes after this. The enables are the last. */
	for (unsigned i = 0; i <= CAM_LDOS; i++) {
		const uint8_t reg = i < CAM_LDOS ? (uint8_t)(c->volt + i) : c->enable, was = i < CAM_LDOS ? cam.volt[i] : cam.enable;
		e = EIO;
		for (unsigned t = 0; e && t < 3; t++) {
			const int now = ldo_steady(cam.chip, reg);
			e = now < 0 ? EIO : 0;
			value = (uint8_t)now;
			err = err ? err : e;
		}
		if (e || value != was) {
			WUJI_LOG("wuji cam: regulator %#x reads %#x, was %#x, %d\n", reg, value, was, e);
			same = false;
			err = EIO;
			cam.others |= e ? 0 : i < CAM_LDOS ? (uint8_t)(1u << i & ~cam.volts) : (uint8_t)(value & CAM_LDO_BITS & ~cam.ours);
		}
	}
	if (!e && !(value & rails)) {
		power_is_off();
	}
	/* Or nothing is on any more and what differs is not ours: under a pin that we have raised, chip_release() can take it from here. */
	if (same || (cam.pmic[PmLdoEnable].saved && !e && !(value & CAM_LDO_BITS) && !cam.volts)) {
		cam.ldo_saved = false;
		return err;
	}
	/* The last way, the chip's enable pin, takes everybody's outputs along: only where we have raised it ourselves (saved), the chip still answers, and
	 * nobody else has been seen, or an output of a camera's is too high. Else it stays as it is, and marked: =0 comes back here, and nothing else is
	 * accepted. */
	const bool high = !e && chip_too_high(cam.chip, value & CAM_LDO_BITS) && cam.pmic[PmLdoEnable].saved;
	const bool alone = high || (cam.pmic[PmLdoEnable].saved && !e && !cam.others);
	WUJI_LOG("wuji cam: REGULATOR NOT RESTORED; its enable pin %s%s\n", alone ? "goes low" : cam.others ? "stays: SOMEBODY ELSE USES IT" :
	    e ? "stays: the chip does not answer" : "stays: it was high before us", alone || !cam.power_at ? "" : "; THE SENSOR MAY STILL HAVE POWER");
	/* Not raised again: the FAN53870 keeps its enables while the pin is low, the other two forget them. */
	for (unsigned t = 0; alone && !cam.cut && t < 3; t++) {
		if (!pmic_output(PmLdoEnable, SOURCE_LOW)) {
			power_is_off();
			cam.pmic[PmLdoEnable].saved = cam.ldo_saved = false;
			cam.cut = true;
		}
	}
	return high ? ERANGE : err;
}

static int
way_back(void)
{
	const struct cam_side *s = &side[cam.lens];
	uint8_t reg[PmicRegs];
	int first = wuji_cam_isp_stop();
	cam.known = false;
#define KEEP(call) do { const int e = (call); first = first && e != ERANGE ? first : e; } while (0)     /* an output too high is not to be missed */
	KEEP(pin_restore(s->sda));     /* no pull-up into a sensor without power */
	KEEP(pin_restore(s->sda + 1u));
	if (cam.clock_on) {
		CAM_NEXT("clock C11A_E0 off");
		const int err = wuji_rpmh_vrm_enable(kMclk, 0);
		cam.clock_on = err != 0;
		cam.offs[CamRails] += !err;
		KEEP(err);
		IOSleep(s->stop_ms);
	}
	KEEP(pmic_restore(s->mclk));     /* before the power goes, in case the clock did not stop */
	if (cam.ldo_saved) {
		int low = cam.pmic[s->reset].saved ? EIO : 0;
		for (unsigned t = 0; low && t < 3; t++) {     /* driven low, and seen to be, before the power goes; which it does all the same */
			low = pmic_read(s->reset, reg);
			if (!low && !pmic_drives(reg, SOURCE_LOW)) {
				KEEP(pmic_drives(reg, SOURCE_HIGH) ? 0 : EIO);     /* neither: not as we left it */
				low = pmic_output(s->reset, SOURCE_LOW);
				IOSleep(1);
			}
			KEEP(low);
		}
		KEEP(ldo_restore());
	}
	if (!cam.ldo_saved) {
		KEEP(chip_release());
	}
	if (!cam.ldo_saved && !cam.pmic[PmLdoEnable].saved) {     /* else =0 needs the bus, and the sensor may still have power: its reset stays low */
		KEEP(pin_restore(LdoSda));
		KEEP(pin_restore(LdoScl));
		KEEP(pmic_restore(s->reset));
	}
	KEEP(wuji_cam_isp_down());
#undef KEEP
	return first;
}

static bool
all_back(void)
{
	bool left = cam.ldo_saved || cam.clock_on || !wuji_cam_isp_back();
	for (unsigned i = 0; i < Pins; i++) {
		left |= cam.pin[i].saved;
	}
	for (unsigned i = 0; i < PmicPins; i++) {
		left |= cam.pmic[i].saved;
	}
	return !left;
}

/* ---- the runs ---- */
#define TRY(call) do { int e_ = go_on(); if (e_ || (e_ = (call))) return e_; } while (0)

static int
sensor_power_and_id(void)
{
	const struct cam_side *s = &side[cam.lens];
	const uint8_t reg[2] = {(uint8_t)(s->id_reg >> 8), (uint8_t)s->id_reg};
	uint8_t id[2] = {0, 0};

	TRY(pmic_output(s->reset, SOURCE_LOW));
	TRY(pmic_output(s->mclk, SOURCE_FUNC2));     /* before the power, so that a refusal costs nothing; the clock is still off */
	IOSleep(1);
	cam.power_at = mach_absolute_time();
	for (unsigned rail = 0; rail < cam_lenses[cam.lens].rails; rail++) {
		cam.ons[rail] += cam.ons[rail] == cam.offs[rail];
		TRY(rail_on(rail));
		IOSleep(1);
	}
	TRY(pmic_output(s->reset, SOURCE_HIGH));
	IOSleep(s->reset_ms);
	CAM_NEXT("clock C11A_E0 on");
	TRY(0);                                     /* canceled: before the clock counts as ours */
	cam.ons[CamRails]++;
	cam.clock_on = true;                        /* before the call: one that timed out may still have gone through */
	const int clock = wuji_rpmh_vrm_enable(kMclk, 1);
	if (clock) {
		return clock;
	}
	IOSleep(s->clock_ms);
	TRY(i2c_open(s->sda));
	CAM_NEXT("sensor %#x: read %#x and %#x", s->addr, s->id_reg, s->id_reg + 1);
	int err = EIO;
	for (unsigned t = 0; !cam.known && t < 3; t++) {
		err = i2c_transfer(s->sda, s->addr, reg, 2, id, 2);
		cam.known = !err && (id[0] << 8 | id[1]) == s->id;
		IOSleep(cam.known ? 0 : 5);
	}
	WUJI_LOG("wuji cam: SENSOR IDENTITY %#x (%#x expected), %d, %u ms after the first rail\n", id[0] << 8 | id[1], s->id, err,
	    ms_since(cam.power_at));
	return err ? err : cam.known ? 0 : ENODEV;
}

static int
way_up(int value)
{
	const struct cam_side *s = &side[cam.lens];
	const struct cam_lens *lens = &cam_lenses[cam.lens];
	const uint8_t pins[4] = {LdoSda, LdoScl, s->sda, s->sda + 1u}, pmic[3] = {PmLdoEnable, s->reset, s->mclk};
	uint8_t reg[3][PmicRegs], enable = 0, volt[CAM_LDOS];
	unsigned chip;
	QcomRpmhResource clock;

	/* Everything that may hang, be missing or belong to somebody else first, with nothing changed yet. */
	for (unsigned i = 0; i < (value == 3 ? 4 : 2); i++) {
		TRY(pin_save(pins[i]));
	}
	CAM_NEXT("read the PMIC pins");
	first_access();
	for (unsigned i = 0; i < 3; i++) {
		const int e = pmic_look(pmic[i], reg[i]);
		if (e && (i < 2 || value == 3)) {     /* only =3 needs the clock's pin */
			return e;
		}
	}
	if (value == 1 && cam.lens == CamRear) {
		bool l3i;
		TRY(wuji_cam_isp_supplies(&l3i));     /* read only, for the log; =113 looks again */
	}
	if (value == 3) {
		CAM_NEXT("look for the clock C11A_E0");
		first_access();
		TRY(wuji_rpmh_find(kMclk, &clock));
	}

	if (!pmic_drives(reg[0], SOURCE_HIGH)) {
		TRY(pmic_output(s->reset, SOURCE_LOW));
		TRY(i2c_open(LdoSda));
		TRY(pmic_output(PmLdoEnable, SOURCE_HIGH));
		IOSleep(10);
	} else {
		TRY(i2c_open(LdoSda));
	}
	TRY(ldo_look(&chip, &enable, volt));
	if (~enable & cam_chips[chip].master) {     /* its outputs would not come up with their bits */
		WUJI_LOG("wuji cam: the regulator's master enable is off: %#x\n", enable);
		return EBUSY;
	}
	if (!lens->rail[0].code[chip]) {
		WUJI_LOG("wuji cam: chip %u is not the one this camera was measured on\n", chip);
		return ENOTSUP;
	}
	/* Any of the seven, on and not by us: the other camera's left on, or, the sixth, another device's. The last way to get our power off
	 * is the chip's enable pin, and that would take all of them along. The front camera's =1 only tells. */
	if ((enable & CAM_LDO_BITS) && (value > 1 || cam.lens == CamRear)) {
		WUJI_LOG("wuji cam: outputs already on: %#x\n", enable);
		return EBUSY;
	}
	if (value == 1) {
		cam.chip = chip;
		return 0;
	}
	if (chip != cam.chip) {
		WUJI_LOG("wuji cam: chip %u, but =1 found %u\n", chip, cam.chip);
		return EIO;
	}
	cam.enable = enable;
	memcpy(cam.volt, volt, sizeof(cam.volt));
	cam.ours = cam.volts = cam.others = 0;
	cam.ldo_saved = true;
	for (unsigned rail = 0; rail < lens->rails; rail++) {
		TRY(rail_voltage(rail));
	}
	return value == 2 ? 0 : sensor_power_and_id();
}

/* One level of the camera cam.lens, up and back, with cam_lock held. */
static int
one_level(int value)
{
	const int step = value < 10 ? value : value - 6, shown = value ? value + 100 * (int)cam.lens : 0;
	int *passed = &cam.passed[cam.lens];
	int err = 0;
	WUJI_LOG("wuji cam: BEGIN %d\n", shown);
	if (value) {
		err = value < 10 ? way_up(value) : wuji_cam_isp_up(cam.lens == CamRear, value);
	}
	const int back = way_back();
	if (value) {
		const bool ok = !err && !back;
		*passed = ok ? MAX(*passed, step) : MIN(*passed, step - 1);
	} else {
		wuji_cam_frame_drop();
	}
	/* =0 has done its work once everything is back, whatever it met on the way; but for an output too high, which comes before all else. */
	err = back == ERANGE ? back : err ? err : value || !all_back() ? back : 0;
	WUJI_LOG("wuji cam: END %d: result %d, taken back %d%s\n", shown, err, back,
	    !all_back() ? " (NOT ALL: WRITE 0)" : cam.cut ? " (REGULATOR HELD OFF: RESTART)" : "");
	return err;
}

static int
run(int asked)
{
	const unsigned lens = asked >= 100 ? CamRear : CamFront;
	const int value = asked - 100 * (int)lens, step = value < 10 ? value : value - 6;
	int err = 0;
	if (value < 0 || value > 13 || (value > 3 && value < 10) || (lens && !value)) {
		return EINVAL;
	}
	if (lens && value > 11 && !WUJI_CAM_L3I_SUBTYPE) {
		WUJI_LOG("wuji cam: =%d refused: how L3I reads has to be seen in Android first\n", asked);
		return ENOTSUP;
	}
	if (!value) {
		__atomic_add_fetch(&cam_stop, 1, __ATOMIC_ACQ_REL);
		lck_mtx_lock(&cam_lock);          /* a run looks at cam_stop between its steps, and every step has an end */
		__atomic_sub_fetch(&cam_stop, 1, __ATOMIC_ACQ_REL);
	} else if (!lck_mtx_try_lock(&cam_lock)) {
		return EBUSY;
	} else if (cam.cut || step > cam.passed[lens] + 1 + (asked == 13) || !all_back()) {
		err = cam.cut || !all_back() ? EPERM : EAGAIN;
		WUJI_LOG("wuji cam: =%d refused: %d (steps passed so far: %d)%s\n", asked, err, cam.passed[lens], cam.cut ? ": RESTART FIRST" : "");
		lck_mtx_unlock(&cam_lock);
		return err;
	}
	if (wuji_sleep_holds()) {
		lck_mtx_unlock(&cam_lock);
		return EBUSY;
	}
	if (value) {
		cam.lens = lens;          /* =0 takes back what the last one left, with its own pins and rails */
	}
	err = one_level(value);
	err = !err && cam.cut ? EPERM : err;     /* all put back, but for the regulator: that =0 cannot do */
	cam.result = !err ? value >= 10 ? asked * 100 : value == 3 ? side[lens].id : value ? asked * 10 + (int)cam.chip : 0 :
	    -err - (!all_back() ? 1000 : cam.cut ? 2000 : 0);
	if (!value && all_back()) {
		wuji_cam_stream_unstuck();
	}
	lck_mtx_unlock(&cam_lock);
	return err;
}

/* ---- the stream (WujiCameraStream.c): a run of its own thread, as long as somebody watches ---- */
bool
wuji_cam_all_off(void)
{
	if (!lck_mtx_try_lock(&cam_lock)) {
		return false;
	}
	const bool off = all_back() && !cam.cut;
	lck_mtx_unlock(&cam_lock);
	return off;
}

int
wuji_cam_stream_begin(void)
{
	if (!lck_mtx_try_lock(&cam_lock)) {
		return EBUSY;
	}
	if (wuji_sleep_holds()) {
		lck_mtx_unlock(&cam_lock);
		return EBUSY;
	}
	if (cam.cut || !all_back()) {
		WUJI_LOG("wuji cam: no stream: %s\n", cam.cut ? "RESTART FIRST" : "WRITE 0 FIRST");
		lck_mtx_unlock(&cam_lock);
		return EPERM;
	}
	cam.stream = true;
	cam.lens = CamFront;
	return 0;
}

int
wuji_cam_stream_up(void *memory)
{
	static const uint8_t check[] = {1, 2, 3, 10, 11};     /* not =12, whose generator sends nothing, nor =13, which is a stream */
	for (unsigned i = 0; i < sizeof(check); i++) {
		int err = cam.passed[cam.lens] > (int)i ? 0 : go_on();
		if (!err && cam.passed[cam.lens] <= (int)i) {
			err = one_level(check[i]);
		}
		if (err) {
			WUJI_LOG("wuji cam: no stream: check =%u gives %d\n", check[i], err);
			return err;
		}
	}
	return wuji_cam_isp_ring_up(memory);
}

int
wuji_cam_stream_end(bool *left)
{
	const int back = way_back();
	bool even = wuji_cam_isp_uneven() < 0;
	for (unsigned i = 0; i <= CamRails; i++) {
		even &= cam.ons[i] == cam.offs[i];
	}
	*left = !all_back();
	WUJI_LOG("wuji cam: stream taken back: %d; switched on and off %s (rails %u, clock %u, first uneven clock or vote %d)%s\n", back,
	    even ? "evenly" : *left ? "not yet evenly" : "UNEVENLY", cam.ons[CamVio], cam.ons[CamRails], wuji_cam_isp_uneven(),
	    *left ? " (NOT ALL: WRITE 0)" : cam.cut ? " (REGULATOR HELD OFF: RESTART)" : "");
	cam.stream = false;
	lck_mtx_unlock(&cam_lock);
	return back;
}

/* ---- what WujiCameraIsp.c needs, during a run ---- */
int
wuji_cam_go_on(void)
{
	return go_on();
}

void
wuji_cam_first_access(void)
{
	first_access();
}

int
wuji_cam_sensor_up(void)
{
	return way_up(3);
}

/* Into this run's sensor; not before it has said, since this power up, that it is the one the registers are for. */
static int
sensor_out(const uint8_t *out, unsigned bytes)
{
	return cam.known ? i2c_transfer(side[cam.lens].sda, side[cam.lens].addr, out, bytes, NULL, 0) : EPERM;
}

int
wuji_cam_sensor_write(uint16_t reg, uint8_t value)
{
	const uint8_t out[3] = {(uint8_t)(reg >> 8), (uint8_t)reg, value};
	return sensor_out(out, 3);
}

int
wuji_cam_sensor_write16(uint16_t reg, uint16_t value)
{
	const uint8_t out[4] = {(uint8_t)(reg >> 8), (uint8_t)reg, (uint8_t)(value >> 8), (uint8_t)value};
	return sensor_out(out, 4);
}

int
wuji_cam_sensor_read(uint16_t reg, uint8_t *value)
{
	const uint8_t out[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
	return i2c_transfer(side[cam.lens].sda, side[cam.lens].addr, out, 2, value, 1);
}

static int
cam_sysctl(struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int value = cam.result;
	const int err = sysctl_handle_int(oidp, &value, 0, req);
	return err || !req->newptr ? err : run(value);
}

SYSCTL_DECL(_kern);
static struct sysctl_oid cam_oid = {
	.oid_parent = &sysctl__kern_children,
	.oid_number = OID_AUTO,
	.oid_kind = CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2,
	.oid_name = kOidName,
	.oid_handler = cam_sysctl,
	.oid_fmt = kOidFmt,
	.oid_descr = kOidText,
	.oid_version = SYSCTL_OID_VERSION,
};

/* LegacyDisplayProbe.cpp, once: switched off, nothing is registered, mapped or read. */
void
wuji_camera_init(void)
{
	uint32_t on = 0;
	const bool given = PE_parse_boot_argn(kBootArg, &on, sizeof(on));
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
	if (!given || on) {
#else
	if (given && on == 1) {
#endif
		sysctl_register_oid(&cam_oid);
		wuji_cam_isp_init();
		wuji_cam_service_publish();
		WUJI_LOG("wuji cam: kern.wuji_cam is there: 1 regulator chip, 2 voltages, 3 sensor identity, 10 to 13 one frame, 0 off; 100 more: the rear camera\n");
	}
}
