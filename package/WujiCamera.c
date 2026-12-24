/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji front camera, step 1: which regulator chip feeds it, and does the sensor answer? No camera clock controller, no power domain,
 * no CSI, no RPMh rail: only the regulator chip, two PMIC pins, one RPMh clock and two bit-banged I2C buses. Step 2, from =10 on, is
 * WujiCameraIsp.c.
 *
 * Boot-arg wuji-cam (macOS: unless =0; iPadOS: only =1) registers kern.wuji_cam (root writes); without it nothing here runs, and until it is written nothing is touched.
 *   =1  the regulator chip's identity, enables and voltages, read only                       reads back 10 + chip
 *   =2  the three voltages written and read back, outputs off; only after =1                 reads back 20 + chip
 *   =3  power up in order, the sensor's identity read, power down; only after =1 and =2      reads back 0xd154
 *   =10 to =13  clocks, versions, color bars, one frame; each only after the one before      reads back 100 times itself
 *   =0  stops a run or a stream, tries again whatever an earlier way back could not put back reads back 0
 * While a program streams (step 3, WujiCameraStream.c), all but =0 give EBUSY, 16.
 * chip: 1 WL2868C, 2 ET5907, 3 FAN53870. A failure reads back as -errno. Every run ends with everything as it was found, read back;
 * if that fails only =0 is accepted. Steps and log lines: docs/2026-12-23-camera-step1.md and -step2.md of the port's workspace.
 *
 * Sources: wuji's Android devicetree; the sensor module's power sequence and this tablet's regulator ranges (out/android-facts-4);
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
CAM_STR(kMclk, "C11A_E0");       /* 19.2 MHz, wuji DT cam-sensor1 clocks <rpmhcc 0x11> */
CAM_STR(kOidName, "wuji_cam");
CAM_STR(kOidFmt, "I");
CAM_STR(kOidText, "Front camera: 1 regulator chip, 2 voltages, 3 sensor identity, 10 clocks, 11 versions, 12 color bars, 13 one frame, 0 off");

#define SENSOR_ADDR    0x36u     /* the sensor module's 0x6c >> 1; an EEPROM shares the bus, so no other address is tried */
#define SENSOR_ID_REG  0x3107u
#define SENSOR_ID      0xd154u
#define UP_MS          2000u     /* power on: no further step after this, so that the way down ends within 3 s */

/* ---- state: what is saved here is still to be put back ---- */
enum { LdoSda, LdoScl, SenSda, SenScl, Pins };
static const uint8_t pin_gpio[Pins] = {28, 29, 115, 116};
struct cam_pin {
	vm_offset_t va;
	uint32_t ctl, io;
	bool saved;
};

/* PMIC GPIO registers, in the order a pin is set up; the way back is the other way round. Names: Linux pinctrl-spmi-gpio.c. */
enum { RegVin, RegPull, RegDrive, RegSource, RegMode, RegEnable, PmicRegs };
static const uint8_t pmic_reg[PmicRegs] = {0x41, 0x42, 0x45, 0x44, 0x40, 0x46};
enum { PmLdoEnable, PmReset, PmMclk, PmicPins };
static const uint16_t pmic_ppid[PmicPins] = {0x690, 0x893, 0x0bf};    /* PMH0110 SID 6 GPIO 9, SID 8 GPIO 12; PMK8850 GPIO 8 */
struct cam_pmic {
	uint8_t reg[PmicRegs];
	bool saved;
};
#define SOURCE_LOW   0x00u
#define SOURCE_HIGH  0x80u
#define SOURCE_FUNC2 0x03u

static struct {
	struct cam_pin pin[Pins];
	struct cam_pmic pmic[PmicPins];
	uint8_t enable, volt[CamRails];    /* the regulator's, when ldo_saved */
	bool ldo_saved, clock_on;
	bool cut;                          /* its enable pin was pulled low to get the power off: only a restart brings it back */
	unsigned chip;                     /* the one =1 found, for the rest of this boot */
	/* the highest step that passed with every one below it: 1 to 3, then 4 to 7 for =10 to =13. =13 does without =12: the test
	 * generator sends no packet on the tablet, nor on another SM8850, where the sensor alone then worked. */
	int passed;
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
static int
pmic_read(unsigned pin, uint8_t reg[PmicRegs])
{
	for (unsigned i = 0; i < PmicRegs; i++) {
		const int err = wuji_spmi_read8(pmic_ppid[pin], pmic_reg[i], &reg[i]);
		if (err) {
			WUJI_LOG("wuji cam: PMIC pin %#x: read %#x -> %d\n", pmic_ppid[pin], pmic_reg[i], err);
			return EIO;
		}
	}
	return 0;
}

static bool
pmic_drives_high(const uint8_t reg[PmicRegs])
{
	const uint8_t mode = reg[RegMode] & 3u;
	return (reg[RegEnable] & 0x80u) && (mode == 1 || mode == 2) && (reg[RegSource] & 0x8fu) == SOURCE_HIGH;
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
		p->saved = true;
	}
	const uint8_t drive = pin == PmMclk ? p->reg[RegDrive] : (uint8_t)((p->reg[RegDrive] & ~3u) | 2u);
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
static int
ldo_read(unsigned chip, uint8_t reg, uint8_t *value)
{
	return i2c_transfer(LdoSda, cam_chips[chip].addr, &reg, 1, value, 1);
}

/* Written and read back. */
static int
ldo_write(uint8_t reg, uint8_t value)
{
	const uint8_t out[2] = {reg, value};
	uint8_t now = 0;
	CAM_NEXT("regulator %#x=%#x", reg, value);
	int err = i2c_transfer(LdoSda, cam_chips[cam.chip].addr, out, 2, NULL, 0);
	if (!err) {
		err = ldo_read(cam.chip, reg, &now);
	}
	if (err || now != value) {
		WUJI_LOG("wuji cam: regulator %#x=%#x: read back %#x, %d\n", reg, value, now, err);
		return EIO;
	}
	return 0;
}

/* One of our three outputs; the other bits stay as they are. */
static int
rail_switch(unsigned rail, bool on)
{
	const uint8_t reg = cam_chips[cam.chip].enable, bit = (uint8_t)(1u << cam_rails[rail].ldo);
	uint8_t now;
	if (ldo_read(cam.chip, reg, &now)) {
		return EIO;
	}
	const uint8_t want = on ? now | bit : now & (uint8_t)~bit;
	return want == now ? 0 : ldo_write(reg, want);
}

/* The only place that sets a voltage of our own. */
static int
rail_voltage(unsigned rail)
{
	const struct cam_chip *c = &cam_chips[cam.chip];
	const unsigned ldo = cam_rails[rail].ldo;
	const int mv = cam_mv(cam.chip, ldo, c->code[rail]);
	if (mv > cam_rails[rail].max_mv) {
		WUJI_LOG("wuji cam: %d mV is above the limit of ldo_%u\n", mv, ldo + 1);
		return ERANGE;
	}
	WUJI_LOG("wuji cam: ldo_%u to %d mV\n", ldo + 1, mv);
	return ldo_write((uint8_t)(c->volt + ldo), c->code[rail]);
}

/* Which chip, and what it does right now. A rail that is on above its limit is an error. */
static int
ldo_look(unsigned *chip, uint8_t *enable, uint8_t volt[CAM_LDOS])
{
	int got[CamChips] = {-1, -1, -1, -1};
	CAM_NEXT("read the regulator at 0x2f and 0x35: identity, enables, voltages");
	for (unsigned i = CamNone + 1; i < CamChips; i++) {
		uint8_t id;
		if (!ldo_read(i, cam_chips[i].id_reg, &id)) {
			got[i] = id;
		}
	}
	*chip = cam_identify(got);
	int err = *chip == CamNone ? ENODEV : 0;
	if (!err) {
		err = ldo_read(*chip, cam_chips[*chip].enable, enable);
	}
	for (unsigned i = 0; !err && i < CAM_LDOS; i++) {
		err = ldo_read(*chip, (uint8_t)(cam_chips[*chip].volt + i), &volt[i]);
	}
	const uint8_t bad = err ? 0 : cam_too_high(*chip, *enable, volt);
	if (bad && cam.pmic[PmLdoEnable].saved) {
		(void)pmic_restore(PmLdoEnable);     /* at once; the way back tries again if this fails */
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

static int
ldo_restore(void)
{
	static const uint8_t down[CamRails] = {CamVana, CamVdig, CamVio};
	const struct cam_chip *c = &cam_chips[cam.chip];
	int err = 0;
	(void)i2c_open(LdoSda);
	for (unsigned i = 0; i < CamRails; i++) {     /* all three, whatever fails */
		int e = EIO;
		for (unsigned t = 0; e && t < 3; t++) {
			e = rail_switch(down[i], false);
		}
		err = err ? err : e;
		IOSleep(1);
	}
	if (!err) {
		power_is_off();
	}
	for (unsigned i = 0; !err && i < CamRails; i++) {     /* only with the outputs known to be off: the old values know no limit */
		err = EIO;
		for (unsigned t = 0; err && t < 3; t++) {
			err = ldo_write((uint8_t)(c->volt + cam_rails[down[i]].ldo), cam.volt[down[i]]);
		}
	}
	uint8_t now = 0;
	if (!err) {
		err = ldo_read(cam.chip, c->enable, &now);
	}
	if (err || now != cam.enable) {
		WUJI_LOG("wuji cam: REGULATOR NOT RESTORED: enables %#x, were %#x, %d; its enable pin goes low\n", now, cam.enable, err);
		/* Not raised again: the FAN53870 keeps its enables while the pin is low, the other two forget what else was on. */
		if (!pmic_output(PmLdoEnable, SOURCE_LOW)) {
			power_is_off();
			cam.pmic[PmLdoEnable].saved = cam.ldo_saved = false;
			cam.cut = true;
		}
		return err ? err : EIO;
	}
	cam.ldo_saved = false;
	return 0;
}

static int
way_back(void)
{
	uint8_t reg[PmicRegs];
	int first = wuji_cam_isp_stop();
#define KEEP(call) do { const int e = (call); first = first ? first : e; } while (0)
	KEEP(pin_restore(SenSda));     /* no pull-up into a sensor without power */
	KEEP(pin_restore(SenScl));
	if (cam.clock_on) {
		CAM_NEXT("clock C11A_E0 off");
		const int err = wuji_rpmh_vrm_enable(kMclk, 0);
		cam.clock_on = err != 0;
		cam.offs[CamRails] += !err;
		KEEP(err);
		IOSleep(1);
	}
	KEEP(pmic_restore(PmMclk));     /* before the power goes, in case the clock did not stop */
	if (cam.ldo_saved) {
		if (cam.pmic[PmReset].saved && !pmic_read(PmReset, reg) && pmic_drives_high(reg)) {
			KEEP(pmic_output(PmReset, SOURCE_LOW));
			IOSleep(1);
		}
		KEEP(ldo_restore());
	}
	if (!cam.ldo_saved) {     /* else =0 needs the bus */
		KEEP(pmic_restore(PmLdoEnable));
		KEEP(pin_restore(LdoSda));
		KEEP(pin_restore(LdoScl));
	}
	KEEP(pmic_restore(PmReset));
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
#define TRY(call) do { const int s = go_on(); if (s) return s; const int e = (call); if (e) return e; } while (0)

static int
sensor_power_and_id(void)
{
	static const uint8_t reg[2] = {SENSOR_ID_REG >> 8, SENSOR_ID_REG & 0xff};
	uint8_t id[2] = {0, 0};

	TRY(pmic_output(PmReset, SOURCE_LOW));
	TRY(pmic_output(PmMclk, SOURCE_FUNC2));     /* before the power, so that a refusal costs nothing; the clock is still off */
	IOSleep(1);
	cam.power_at = mach_absolute_time();
	for (unsigned rail = 0; rail < CamRails; rail++) {
		cam.ons[rail] += cam.ons[rail] == cam.offs[rail];
		TRY(rail_switch(rail, true));
		IOSleep(1);
	}
	TRY(pmic_output(PmReset, SOURCE_HIGH));
	IOSleep(4);
	CAM_NEXT("clock C11A_E0 on");
	cam.ons[CamRails]++;
	cam.clock_on = true;                        /* before the call: one that timed out may still have gone through */
	TRY(wuji_rpmh_vrm_enable(kMclk, 1));
	IOSleep(11);                                /* 1 ms, and 10 ms more as UniXNU-OPPO */
	TRY(i2c_open(SenSda));
	CAM_NEXT("sensor 0x36: read 0x3107 and 0x3108");
	int err = EIO;
	for (unsigned t = 0; err && t < 3; t++) {
		err = i2c_transfer(SenSda, SENSOR_ADDR, reg, 2, id, 2);
		IOSleep(err ? 5 : 0);
	}
	WUJI_LOG("wuji cam: SENSOR IDENTITY %#x (%#x expected), %d, %u ms after the first rail\n", id[0] << 8 | id[1], SENSOR_ID, err,
	    ms_since(cam.power_at));
	return err ? err : (id[0] << 8 | id[1]) == SENSOR_ID ? 0 : ENODEV;
}

static int
way_up(int value)
{
	uint8_t reg[PmicPins][PmicRegs], enable = 0, volt[CAM_LDOS];
	unsigned chip;
	QcomRpmhResource clock;

	/* Everything that may hang, be missing or belong to somebody else first, with nothing changed yet. */
	for (unsigned pin = 0; pin < (value == 3 ? Pins : SenSda); pin++) {
		TRY(pin_save(pin));
	}
	CAM_NEXT("read the PMIC pins");
	first_access();
	for (unsigned pin = 0; pin < PmicPins; pin++) {
		const int e = pmic_look(pin, reg[pin]);
		if (e && (pin != PmMclk || value == 3)) {     /* only =3 needs the clock's pin */
			return e;
		}
	}
	if (value == 3) {
		CAM_NEXT("look for the clock C11A_E0");
		first_access();
		TRY(wuji_rpmh_find(kMclk, &clock));
	}

	if (!pmic_drives_high(reg[PmLdoEnable])) {
		TRY(pmic_output(PmReset, SOURCE_LOW));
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
	if (value == 1) {
		cam.chip = chip;
		return 0;
	}
	if (chip != cam.chip) {
		WUJI_LOG("wuji cam: chip %u, but =1 found %u\n", chip, cam.chip);
		return EIO;
	}
	if (enable & CAM_RAIL_BITS) {     /* on, and not by us: changing or switching off a live rail is somebody else's decision */
		WUJI_LOG("wuji cam: rails already on: %#x\n", enable);
		return EBUSY;
	}
	cam.enable = enable;
	for (unsigned rail = 0; rail < CamRails; rail++) {
		cam.volt[rail] = volt[cam_rails[rail].ldo];
	}
	cam.ldo_saved = true;
	for (unsigned rail = 0; rail < CamRails; rail++) {
		TRY(rail_voltage(rail));
	}
	return value == 2 ? 0 : sensor_power_and_id();
}

/* One level, up and back, with cam_lock held. */
static int
one_level(int value)
{
	const int step = value < 10 ? value : value - 6;
	int err = 0;
	WUJI_LOG("wuji cam: BEGIN %d\n", value);
	if (value) {
		err = value < 10 ? way_up(value) : wuji_cam_isp_up(false, value);
	}
	const int back = way_back();
	if (value) {
		const bool ok = !err && !back;
		cam.passed = ok ? MAX(cam.passed, step) : MIN(cam.passed, step - 1);
	} else {
		wuji_cam_frame_drop();
	}
	err = err ? err : back;
	WUJI_LOG("wuji cam: END %d: result %d, taken back %d%s\n", value, err, back,
	    !all_back() ? " (NOT ALL: WRITE 0)" : cam.cut ? " (REGULATOR HELD OFF: RESTART)" : "");
	return err;
}

static int
run(int value)
{
	const int step = value < 10 ? value : value - 6;
	int err = 0;
	if (value < 0 || value > 13 || (value > 3 && value < 10)) {
		return EINVAL;
	}
	if (!value) {
		__atomic_add_fetch(&cam_stop, 1, __ATOMIC_ACQ_REL);
		lck_mtx_lock(&cam_lock);          /* a run looks at cam_stop between its steps, and every step has an end */
		__atomic_sub_fetch(&cam_stop, 1, __ATOMIC_ACQ_REL);
	} else if (!lck_mtx_try_lock(&cam_lock)) {
		return EBUSY;
	} else if (cam.cut || step > cam.passed + 1 + (value == 13) || !all_back()) {
		err = cam.cut || !all_back() ? EPERM : EAGAIN;
		WUJI_LOG("wuji cam: =%d refused: %d (steps passed so far: %d)%s\n", value, err, cam.passed, cam.cut ? ": RESTART FIRST" : "");
		lck_mtx_unlock(&cam_lock);
		return err;
	}
	if (wuji_sleep_holds()) {
		lck_mtx_unlock(&cam_lock);
		return EBUSY;
	}
	err = one_level(value);
	cam.result = err ? -err : value >= 10 ? value * 100 : value == 3 ? (int)SENSOR_ID : value ? value * 10 + (int)cam.chip : 0;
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
	return 0;
}

int
wuji_cam_stream_up(void *memory)
{
	static const uint8_t check[] = {1, 2, 3, 10, 11};     /* not =12, whose generator sends nothing, nor =13, which is a stream */
	for (unsigned i = 0; i < sizeof(check); i++) {
		int err = cam.passed > (int)i ? 0 : go_on();
		if (!err && cam.passed <= (int)i) {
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

int
wuji_cam_sensor_write(uint16_t reg, uint8_t value)
{
	const uint8_t out[3] = {(uint8_t)(reg >> 8), (uint8_t)reg, value};
	return i2c_transfer(SenSda, SENSOR_ADDR, out, 3, NULL, 0);
}

int
wuji_cam_sensor_write16(uint16_t reg, uint16_t value)
{
	const uint8_t out[4] = {(uint8_t)(reg >> 8), (uint8_t)reg, (uint8_t)(value >> 8), (uint8_t)value};
	return i2c_transfer(SenSda, SENSOR_ADDR, out, 4, NULL, 0);
}

int
wuji_cam_sensor_read(uint16_t reg, uint8_t *value)
{
	const uint8_t out[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
	return i2c_transfer(SenSda, SENSOR_ADDR, out, 2, value, 1);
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
		WUJI_LOG("wuji cam: kern.wuji_cam is there: 1 regulator chip, 2 voltages, 3 sensor identity, 10 to 13 one frame, 0 off\n");
	}
}
