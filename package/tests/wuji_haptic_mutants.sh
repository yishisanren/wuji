# The deliberate defects of wuji_haptic_host.sh: text of WujiHaptic.c, what it becomes
# what is looked at
mutant '0x103c0000, 0x103c0000}' '0x003c0000, 0x003c0000}'
mutant '{"core2x", Branches, 0x15c, 1u << 31, 0}' '{"core2x", Branches, 0x15c, 0, 0}'
mutant '{"se6", Source, 0x644, 1u << 31, 0}' '{"se6", Source, 0x644, 0, 0}'
mutant '{"se6", Source, 0x644,' '{"se6", Source, 0x3cc,'
mutant '{"level0", Source, 0x670, 0x371e, 0}' '{"level0", Source, 0x670, 0, 0}'
mutant '{"ifdis", Engine, GENI_IF_DISABLE, 1, 0}' '{"ifdis", Engine, GENI_IF_DISABLE, 0, 0}'
mutant '{"status", Engine, 0x40, 0x1001, 0}' '{"status", Engine, 0x40, 0x1000, 0}'
mutant 'GENI_CLK_CFG, ~0u, 0x21}' 'GENI_CLK_CFG, 1, 1}'
mutant 'GENI_SCL_COUNTERS, ~0u, 0x302c16}' 'GENI_SCL_COUNTERS, 0, 0}'
mutant '{"gsi", Engine, 0xe18, 0xf, 0}' '{"gsi", Engine, 0xe18, 0, 0}'
mutant '{"sda", Sda, 0, 0x38, 0}' '{"sda", Sda, 0, 0x3c, 0}'
mutant '{"rst_l", ResetL, 0, 0x3c, 0}' '{"rst_l", ResetL, 0, 0x38, 0}'
mutant 'Rest = Clocks + 6' 'Rest = Clocks + 5'
mutant '*const rest = off ? off : look(' '*const rest = look('
mutant 'return pins ? pins : ready' 'return ready'
mutant 'if (!why && (now.value[i]' 'if ((now.value[i]'
mutant '1000, VM_WIMG_IO))) return "mapping";' '1000, VM_WIMG_IO))) continue;'
# never above 28, no boost, CONT, counted
mutant 'levels[3] = {14, 20, 28}' 'levels[3] = {14, 20, 29}'
mutant 'levels[3] = {14, 20, 28}' 'levels[3] = {14, 14, 28}'
mutant '0x80 | level, true)' 'level, true)'
mutant 'set(c, LEVEL2, 0x7f, level, true)' 'NULL'
mutant '{0x06, 0x60, 0, false}' '{0x06, 0x40, 0, false}'
mutant '{0x4c, 0x40, 0, false}, ' ''
mutant '{0x18, 0xe0, 0, false}' '{0x18, 0x00, 0, false}'
mutant '{0x06, 0x60, 0, false}' '{0x06, 0x60, 0, true}'
mutant '{0x20, 0xff, 2, true}' '{0x20, 0xff, 6, true}'
mutant '{0x21, 0xff, 4, true}' '{0x21, 0xff, 8, true}'
mutant '{0x22, 0x1f, 15, true}, ' ''
mutant '{0x4e, 0x07, 2, true}' '{0x4e, 0x07, 4, true}'
mutant '0x1f, 0x16, true}' '0x1f, 0x14, true}'
mutant 'if (!ours) return "not reset";' ''
mutant '(bus.data & mask) == value ? NULL : "not taken"' 'NULL'
mutant '(bus.data & ~mask) | value' 'value'
mutant '	if (!why) why = transfer(chip, reg, 1, 0);' ''
# the transfers
mutant 'const char *why = clocks();
	int is' 'const char *why = NULL;
	int is'
mutant '		if ((why = clocks())) return why;    /* right before either */
' ''
mutant '		delay(20);
		if ((why = clocks())) return why;    /* right before either */
		if (i == 250) (void)geni_i2c_timeout(&bus);
		else is' '		if (i == 250) (void)geni_i2c_timeout(&bus);
		delay(20);
		if ((why = clocks())) return why;
		is'
mutant 'if (i == 250) (void)geni_i2c_timeout(&bus);
		else ' ''
mutant '(void)geni_i2c_timeout(&bus);
		else is' '(void)geni_i2c_timeout(&bus);
		is'
mutant 'if (i == 250)' 'if (i && i % 200 == 0)'
mutant 'i < 500; i++' 'i < 250; i++'
mutant 'is == GeniPending || bus.error == GeniErrTimeout ? "timeout"' 'bus.error == GeniErrTimeout ? "timeout"'
mutant 'return is == GeniDone ? NULL :' 'return is != GeniPending ? NULL :'
mutant '{0x5a, 0x5b}' '{0x5b, 0x5a}'
mutant 'now.id[c] != 0x9370' '(now.id[c] & 0xff00) != 0x9300'
mutant '(bus.rx & 0xff) << 8 | (bus.rx >> 8 & 0xff)' 'bus.rx & 0xffff'
# the pins
mutant 'wuji_audio_gpio(216, 0, 0, 2, high);' ''
mutant 'wuji_audio_gpio(215, 0, 0, 2, high);' 'wuji_audio_gpio(215, 0, 0, 2, true);'
mutant 'if (!reset(high)) return "reset pins";' '(void)reset(high);'
mutant '	(void)look(0, Clocks);
	return' '	return'
mutant 'pin_is(RstR, 0x23c, 0x200, 2, high) && ' ''
mutant ' && pin_is(RstL, 0x23c, 0x200, 2, high)' ''
mutant 'pin_is(RstR, 0x23c,' 'pin_is(RstR, 0x200,'
mutant 'pin_is(RstL, 0x23c, 0x200,' 'pin_is(RstL, 0x3c, 0,'
mutant ' && (v[0] >> 11 & 3) != 1' ''
mutant ' && !(v[1] & bit) == !level' ''
mutant 'pin_is(PinSda, 0x3c, 4, 1, true) && ' ''
mutant ' && pin_is(PinScl, 0x3c, 4, 1, true)' ''
mutant 'pin_is(PinSda, 0x3c, 4,' 'pin_is(PinSda, 0, 0,'
mutant '	if (!bus_is_ours()) return "bus pins";       /* read 2 ms after they became SE6'"'"'s */
' ''
mutant 'ready && !(bus_is_ours() && resets_are(true)) ? "pins" : rest' 'rest'
mutant 'ready && !(bus_is_ours() && resets_are(true))' 'ready && !bus_is_ours()'
mutant 'ready && !(bus_is_ours() && resets_are(true))' 'ready && !resets_are(true)'
mutant 'ready && !(bus_is_ours()' '!(bus_is_ours()'
mutant 'check(state == Ready)' 'check(false)'
mutant 'IOSleep(high ? 5 : 2);' 'IOSleep(high ? 3 : 2);'
mutant 'unsigned high = 0; high < 2' 'unsigned high = 1; high < 2'
mutant '	if ((why = clocks())) return why;
	if (geni' '	why = NULL;
	if (geni'
mutant 'delay(100);' 'delay(60);'
mutant 'if (!asked || state != Ready) delay(100);' 'if (!asked) delay(100);'
mutant 'if (!asked || state != Ready) delay(100);' 'if (state != Ready) delay(100);'
# both are looked at first
mutant 'if (setup[i].ours == ours) why' 'why'
mutant 'for (unsigned ours = 0; ours < 2; ours++) for (unsigned c = 0; !why && c < 2; c++) {' 'for (unsigned c = 0; !why && c < 2; c++) for (unsigned ours = 0; !why && ours < 2; ours++) {'
mutant 'if (!why && now.id[c] != 0x9370) why = "chip";' ''
# the tap
mutant 'for (unsigned c = 0; !why && c < 2; c++) why = transfer(c, GO, 0, 1);' 'for (unsigned c = 0; c < 2; c++) why = transfer(c, GO, 0, 1);'
mutant 'for (unsigned c = 0; !why && c < 2; c++) why = transfer(c, GO, 0, 1);' 'for (unsigned c = 0; !why && c < 1; c++) why = transfer(c, GO, 0, 1);'
mutant '(now.tap.after[0] | now.tap.after[1]) & 0x0f' 'now.tap.after[0] & 0x0f'
mutant '(now.tap.after[0] | now.tap.after[1]) & 0x0f' 'now.tap.after[1] & 0x0f'
mutant '(now.tap.after[0] | now.tap.after[1]) & 0x0f' 'now.tap.after[0] | now.tap.after[1]'
mutant 'LIMIT_US 60000u' 'LIMIT_US 70000u'
mutant 'LIMIT_US 60000u' 'LIMIT_US 55000u'
mutant 'if (!why && us > LIMIT_US) why = "does not stop";' ''
mutant '		if (!why && us > LIMIT_US) why = "does not stop";            /* nor if it is only now known that it has */
		if (!((now.tap.after[0] | now.tap.after[1]) & 0x0f)) break;' '		if (!((now.tap.after[0] | now.tap.after[1]) & 0x0f)) break;
		if (!why && us > LIMIT_US) why = "does not stop";'
mutant 'us < LIMIT_US ? MIN(ms, (LIMIT_US - us) / 1000) : 0' 'ms'
mutant 'us < LIMIT_US ? MIN(ms, (LIMIT_US - us) / 1000) : 0' 'MIN(ms, (LIMIT_US - us) / 1000)'
mutant '	const uint64_t from = now_us();
	for (unsigned c = 0; !why && c < 2; c++) why = transfer(c, GO, 0, 1);
	if (why) return why;
' '	for (unsigned c = 0; !why && c < 2; c++) why = transfer(c, GO, 0, 1);
	if (why) return why;
	delay(3000);
	const uint64_t from = now_us();
'
mutant 'ms = 31; !why' 'ms = 20; !why'
mutant '	if (!why) why = faults();
	if (why || ' '	if (why || '
mutant '	if (!why) why = faults();
	now.plays' '	now.plays'
mutant '(now.tap.irq[0] | now.tap.irq[1]) & 0x26' 'now.tap.irq[0] & 0x26'
mutant '& 0x26 ?' '& 0x22 ?'
mutant '& 0x26 ?' '& 0x24 ?'
mutant '& 0x26 ?' '& 0x06 ?'
mutant '& 0x26 ?' '& 0x27 ?'
mutant 'now.plays += !why;' 'now.plays++;'
mutant 'if (why || !wuji_display_lit(&offs_now) || offs_now != offs) return why;' 'if (why) return why;'
mutant ' || offs_now != offs' ''
mutant '!wuji_display_lit(&offs_now) || offs_now' '!wuji_display_lit(&offs_now) || 0 * offs_now'
mutant 'offs_now != offs) return why;' 'offs_now != offs) return "screen";'
# the end
mutant 'return low ? "low" : "not-low";' 'return "low";'
mutant '	if (!clocks()) {
		se_write' '	{
		se_write'
mutant '& ~GENI_SE_M_IRQ_EN' ''
mutant '	opened = true;' ''
mutant 'if (!asked || why) resets = close_chips();' 'if (!asked) resets = close_chips();'
mutant 'if (!asked || why) resets = close_chips();' 'if (why) resets = close_chips();'
mutant 'asked || opened ? check(state == Ready) : NULL' 'asked ? check(state == Ready) : NULL'
mutant 'if (!why && asked != Look && (asked || opened)) {' 'if (asked != Look && (asked || opened)) {'
mutant 'if (!why && asked != Look && (asked || opened)) {' 'if (!why && asked != Look) {'
mutant 'if (!why && asked != Look && (asked || opened)) {' 'if (!why && (asked || opened)) {'
# who asks, and when
mutant 'if (asked && state != Ready) why = open_chips();' 'if (asked && state == Unchecked) why = open_chips();'
mutant 'asked == Look && state != Ready ? Checked : Ready' 'asked == Look ? Checked : Ready'
mutant 'asked == Look && state != Ready ? Checked : Ready' 'Ready'
mutant 'h.state = why ? Off :' 'h.state = why ? Unchecked :'
mutant '		h.seen = now;' ''
mutant '		h.resets = resets;' '		h.resets = "low";'
mutant 'if (!tap && !kauth_cred_issuser(kauth_cred_get())) return EPERM;' ''
mutant '!tap && !kauth_cred_issuser' '!kauth_cred_issuser'
mutant '!tap && !kauth_cred_issuser' '!what && !kauth_cred_issuser'
mutant '!tap && !kauth_cred_issuser' 'what == Look && !kauth_cred_issuser'
mutant '!tap && !kauth_cred_issuser' '!tap && req->oldptr && !kauth_cred_issuser'
mutant ' | CTLFLAG_ANYBODY' ''
mutant 'req->newlen > 2 ? EINVAL' 'req->newlen > 8 ? EINVAL'
mutant "text[0] > '3' ||" "text[0] > '4' ||"
mutant ' || text[1]) return' ') return'
mutant 'if (h.state == Off || h.off) err = what ? ENXIO : 0;' 'if (h.state == Off) err = what ? ENXIO : 0;'
mutant 'if (h.state == Off || h.off) err = what ? ENXIO : 0;' 'if (h.off) err = what ? ENXIO : 0;'
mutant 'err = what ? ENXIO : 0;' 'err = ENXIO;'
mutant '!lit || wuji_sleep_holds() ||' 'wuji_sleep_holds() ||'
mutant '!lit || wuji_sleep_holds() ||' '!lit ||'
mutant '!lit || wuji_sleep_holds() ||' '!lit || (what && wuji_sleep_holds()) ||'
mutant '(what && h.asked)) err' '0) err'
mutant '(what && h.asked)) err' 'h.asked) err'
mutant 'const bool lit = !tap ||' 'const bool lit = what == Look ||'
mutant 'const bool lit = !tap ||' 'const bool lit = !what ||'
# how often
mutant 'GAP_US = 40000' 'GAP_US = 39000'
mutant 'GAP_US = 40000' 'GAP_US = 41000'
mutant 'MOST = 100' 'MOST = 101'
mutant 'MOST = 100' 'MOST = 99'
mutant 'MOST_US = 10000000' 'MOST_US = 9900000'
mutant 'MOST_US = 10000000' 'MOST_US = 10100000'
mutant '(at < h.next || at < h.again[h.oldest])' 'at < h.again[h.oldest]'
mutant '(at < h.next || at < h.again[h.oldest])' 'at < h.next'
mutant '(at < h.next || at < h.again[h.oldest])' '(at <= h.next || at < h.again[h.oldest])'
mutant '(at < h.next || at < h.again[h.oldest])' '(at < h.next || at <= h.again[h.oldest])'
mutant 'else if (tap && (at' 'else if (what && (at'
mutant 'else if (tap && (at' 'else if (tap && !kauth_cred_issuser(0) && (at'
mutant ')) err = EAGAIN;' ')) err = 0;'
mutant '		if (tap) {
			h.next' '		if (what) {
			h.next'
mutant '	else if (tap && (at < h.next || at < h.again[h.oldest])) err = EAGAIN;
	else {
		if (tap) {
			h.next = at + GAP_US;
' '	else if (tap && (at < h.next || at < h.again[h.oldest])) {err = EAGAIN; h.next = at + GAP_US;}
	else {
		if (tap) {
			h.next = at + GAP_US;
'
mutant 'h.oldest = (h.oldest + 1) % MOST;' 'h.oldest = MIN(h.oldest + 1, MOST - 1);'
mutant '		} else h.off = true;' '		} else h.off = true, h.offs = offs;'
mutant '		} else h.off = true;' '		} else if (!h.asked) h.off = true;'
mutant 'err || under_way() ? "before"' 'under_way() ? "before"'
mutant 'h.state == Off ? h.resets' 'h.why ? "low"'
mutant 'i < 50; i++' 'i < 2; i++'
mutant '		thread_wakeup(&h);' ''
mutant '		thread_wakeup(&h);
	}
' '	}
	thread_wakeup(&h);
'
mutant 'if (!busy && h.state != Off) h.state = Unchecked;' ''
mutant 'if (!busy && h.state != Off) h.state = Unchecked;' 'if (h.state != Off) h.state = Unchecked;'
mutant 'if (!busy && h.state != Off) h.state = Unchecked;' 'if (!busy) h.state = Unchecked;'
mutant 'if (!lck_mtx_try_lock(&haptic_lock)) return true;' 'if (!lck_mtx_try_lock(&haptic_lock)) return false;'
mutant 'const bool busy = under_way();' 'const bool busy = false;'
mutant '|| wanted != 1 ||' '|| !wanted ||'
mutant '!PE_parse_boot_argn("wuji-haptic", &wanted, sizeof(wanted)) || wanted != 1' '(PE_parse_boot_argn("wuji-haptic", &wanted, sizeof(wanted)) && wanted != 1)'
mutant 'char text[768]' 'char text[512]'
