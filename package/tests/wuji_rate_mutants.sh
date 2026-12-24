# For wuji_rate_host.sh MUTATE=1: one defect each, all to be caught. mutant <file> <old> <new>
D=WujiDpu.c S=WujiDisplayStandby.cpp P0=WujiDpuPresent.cpp B0=BootDiagExport.c L=WujiBacklight.cpp
# Nothing is on its way when the panel is switched.
mutant $D '	if (!wuji_dpu_still()) {
		return false;
	}
	(void)__atomic' '	(void)__atomic'
mutant $S 'if (!st->held && !st->shut) (void)wuji_dpu_refresh(true);' 'if (!st->held) (void)wuji_dpu_refresh(true);'
mutant $S 'if (!st->held && !st->shut) (void)wuji_dpu_refresh(true);' 'const bool go = !st->held && !st->shut; IOLockUnlock(st->lock); if (go) (void)wuji_dpu_refresh(true); IOLockLock(st->lock);'
mutant $S '    else if (!wuji_dpu_rate_stop()) why = kWhyMoving;' '    else if (!wuji_dpu_rate_stop()) {}
    if (why) {}'
mutant $S '        else st->shut = false;' ''
mutant $S '        if (!st->held) (void)wuji_dpu_refresh(true);
        if (sent' '        if (sent'
# 120 Hz first, and the boot's survey before it.
mutant $S '!wuji_dpu_survey_end()) {*run = true; return kSurveyMs;}' '!wuji_dpu_survey_end()) return kSurveyMs;'
mutant $S '    if (survey == 1u || survey == 4u) {   //' '    if ((survey == 1u || survey == 4u) && r.id == r.doing) {   //'
mutant $S '    if (survey == 1u || survey == 4u) {   //' '    if (survey == 1u) {   //'
mutant $P0 'if (!surveyTurns(1u, 2u)) SURVEY(0u);' ''
mutant $P0 'if (!surveyTurns(1u, 2u)) SURVEY(0u);' 'SURVEY(2u);'
mutant $P0 '    SURVEY(1u);' ''
mutant $D '((ar & AUTOREFRESH_EN) ? ar : __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST)) == AUTOREFRESH_EACH' 'true'
mutant $D '((ar & AUTOREFRESH_EN) ? ar : __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST)) == AUTOREFRESH_EACH' 'ar == AUTOREFRESH_EACH'
mutant $D '	__atomic_store_n(&dpu_kept, AUTOREFRESH_EACH, __ATOMIC_SEQ_CST);' ''
mutant $S '            if (hz == kBase && r.sent) rateWorse(st, why);' '            if (false) rateWorse(st, why);'
mutant $S '            if (hz == kBase && r.sent) rateWorse(st, why);' '            if (hz == kBase) rateWorse(st, why);'
mutant $S '            if (hz == kBase && r.sent) rateWorse(st, why);' '            if (r.sent) rateWorse(st, why);'
mutant $S '!wuji_dpu_rate_is(kRates[0].count) && (why' '(why'
mutant $S 'if ((r.allowed & ~kRates[0].bit) && ' 'if ('
mutant $S 'if ((r.allowed & ~kRates[0].bit) && ' 'if (r.allowed && '
mutant $S ' : r.hz != kBase && wuji_dpout_busy() ? kWhyBusy : kWhyNone;' ' : kWhyNone;'
mutant $S ' : r.hz != kBase && wuji_dpout_busy() ? kWhyBusy : kWhyNone;' ' : wuji_dpout_busy() ? kWhyBusy : kWhyNone;'
mutant $D '&dpu_intf1, __ATOMIC_ACQUIRE) && !sc.ready && ' '&dpu_intf1, __ATOMIC_ACQUIRE) && '
mutant $D 'return dpu_va && __atomic_load_n(&dpu_intf1, __ATOMIC_ACQUIRE) &&' 'return dpu_va &&'
# T288 1: a start that gets lost.
mutant $D '	(void)__atomic_compare_exchange_n(&dpu_kept, &none, AUTOREFRESH_EACH, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
	return true;' '	return __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST) != none;'
mutant $S 'if (sent && !st->held && !wuji_dpu_rate_is(row.count)) {why = kWhyResume; r.set = 0;}
        else st' 'st'
# 2: shut until all of 120 has been sent and has read back.
mutant $S '    if (sent ? !why : known) {' '    if (true) {'
mutant $S '    if (sent ? !why : known) {' '    if (!sent || !why) {'
mutant $S '            if (st->shut) run = true;                   //' '            //'
mutant $S '!st->still && st->state == SHENG_DISP_STATE_ASLEEP) {' '!st->still && !st->shut && st->state == SHENG_DISP_STATE_ASLEEP) {'
mutant $S ' || (st->still && st->shut) ? EIO' ' ? EIO'
mutant $S '!st->held && !st->frozen && !st->shut && ' '!st->held && !st->frozen && '
mutant $S '        if (st->shut || r.set != kBase) {' '        if (r.set != kBase && r.set) {'
mutant $S '    r.step = st->shut || r.set != kBase ? kRateBack : kRateIdle;' '    r.step = r.set && r.set != kBase ? kRateBack : kRateIdle;'
mutant $S '    ++r.lost;
    st->shut = true;' '    ++r.lost;'
mutant $S '    (void)wuji_dpu_rate_stop();   //' '    //'
mutant $S '    ++r.lost;' ''
# 3: a panel that is not lit is none.
mutant $S 'return st->state == SHENG_DISP_STATE_AWAKE && !__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE);}
bool rateLit' 'return st->state == SHENG_DISP_STATE_AWAKE;}
bool rateLit'
mutant $S 'if (st->state == SHENG_DISP_STATE_FAULTED || __atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) {rateFault' 'if (__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) {rateFault'
mutant $S 'if (st->state == SHENG_DISP_STATE_FAULTED || __atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) {rateFault' 'if (st->state == SHENG_DISP_STATE_FAULTED) {rateFault'
mutant $S 'if (r.dead || st->state == SHENG_DISP_STATE_FAULTED || ' 'if (st->state == SHENG_DISP_STATE_FAULTED || '
mutant $S '    if (why) r.why = why;
    st->cycle' '    st->cycle'
mutant $S '        if (!st->shut || !rateOn(st) || r.lights == st->audit.wakes) return kIdleMs;' '        return kIdleMs;'
mutant $S '        if (!st->shut || !rateOn(st) || r.lights == st->audit.wakes) return kIdleMs;' '        if (!st->shut || !rateOn(st)) return kIdleMs;'
mutant $S '        r.step = r.dead ? kRateFault : kRateIdle;' '        r.step = kRateIdle;'
# 4: the survey and the machine's sleep.
mutant $S '    if (survey && survey != 2u) return EAGAIN;' '    if (survey == 1u) return EAGAIN;'
mutant $S '    if (survey && survey != 2u) return EAGAIN;' ''
mutant $S 'if (mach_absolute_time() < r.survey || ' 'if (true || '
mutant $D '	if (!SURVEY_WRITES()) {
		return;
	}
	const bool idle' '	(void)SURVEY_WRITES();
	const bool idle'
mutant $D '		if (!SURVEY_WRITES()) {
			return;
		}
		const bool idle2' '		(void)SURVEY_WRITES();
		const bool idle2'
mutant $D '	const bool idle = dpu_autorefresh_set(AUTOREFRESH_EN | 1u, vdisplay, &us);
	SURVEY_WROTE();' '	const bool idle = dpu_autorefresh_set(AUTOREFRESH_EN | 1u, vdisplay, &us);'
mutant $S '        r.doing = r.id;
        r.hz = r.want;
        rateBack(st, kWhySurvey);' '        rateBack(st, kWhySurvey);'
mutant $S '!dsiReady() || !survey || survey == 3u) err = ENXIO;' '!dsiReady() || !survey) err = ENXIO;'
mutant $S '!dsiReady() || !survey || survey == 3u) err = ENXIO;' '!dsiReady() || survey == 3u) err = ENXIO;'
# 5: not one look before it is known that there is something to look at.
mutant $S ' (wuji_backlight_dsi0_read(0x4u) & 5u) == 5u;' ' true;'
mutant $S 'if (!lit || !rateReady(st) || !wuji_dpu_rate_ready()) {' 'if (!lit) {'
mutant $S '        if (!rateReady(st)) {r.good = 0; *why = kWhyState; return false;}' '        if (st->unlit) return false;'
# 6: nobody wants it any more.
mutant $S '            dropped = rateDropped(st);' ''
mutant $S 'return !rateLit(st) ? kWhyDark : r.id != r.doing ?' 'return r.id != r.doing ?'
mutant $S 'return !rateLit(st) ? kWhyDark : r.id != r.doing ? kWhyNewer :' 'return !rateLit(st) ? kWhyDark :'
mutant $S '            if ((why = rateSend(st, kBase, false))) rateWorse(st, why);' '            if ((why = rateSend(st, kBase, true))) rateWorse(st, why);'
mutant $S '            if (!wuji_backlight_panel_open(kAgain)) wuji_backlight_panel_give_up();' ''
# 7: the level.
mutant $L '    noteLevel(level, done ? 0u : kGateKept | level);
    IOLockUnlock(gFifo);' '    IOLockUnlock(gFifo);
    noteLevel(level, done ? 0u : kGateKept | level);'
mutant $L '    noteLevel(level, done ? 0u : kGateKept | level);' '    if (done) noteLevel(level, 0u);'
mutant $L '    noteLevel(level, done ? 0u : kGateAsleep | kGateKept | level);' '    noteLevel(level, 0u);'
mutant $L 'gWritten ? (uint32_t)native_backlight_stats[2] & kMaxLevel : kDefaultLevel;' '(uint32_t)native_backlight_stats[2] & kMaxLevel;'
mutant $L 'gWritten ? (uint32_t)native_backlight_stats[2] & kMaxLevel : kDefaultLevel;' 'native_backlight_stats[2] ? (uint32_t)native_backlight_stats[2] & kMaxLevel : kDefaultLevel;'
mutant $L '    if ((gGate & kGateKept) && (!lit' '    if (false && (!lit'
mutant $L '    const bool done = level == shown || kickLevel(level);' '    const bool done = lit || kickLevel(level);'
mutant $L '    gGate |= kGateAsleep;' '    gGate = kGateAsleep;'
mutant $L '    gGate &= ~kGateAsleep;' ''
mutant $S '        else if (!wuji_backlight_panel_open(kAgain)) why = kWhyCommand;' '        else (void)wuji_backlight_panel_open(kAgain);'
mutant $S '    if (!wuji_backlight_panel_open(level)) return false;' '    (void)wuji_backlight_panel_open(level);'
mutant $S '    if (!ok) wuji_backlight_panel_give_up();' ''
mutant $S '    else if (!wuji_backlight_panel_sleep()) why = kWhyCommand;' ''
mutant $S '    wuji_backlight_panel_give_up();
    WUJI_LOG' '    WUJI_LOG'
# 8: what the panel runs at.
mutant $S '    else if (!tear && hz != kBase && r.tes && !*why) *why = kWhyTear;' ''
mutant $S '    else if (!tear && hz != kBase && r.tes && !*why) *why = kWhyTear;' '    else if (!tear && hz != kBase && !*why) *why = kWhyTear;'
mutant $S '    else if (!tear && hz != kBase && r.tes && !*why) *why = kWhyTear;' '    else if (!tear && !*why) *why = kWhyTear;'
mutant $S '    r.panel = tear && r.tes == 2 && !*why ? hz : 0;' '    r.panel = !*why ? hz : 0;'
mutant $S '    r.panel = tear && r.tes == 2 && !*why ? hz : 0;' '    r.panel = tear && r.tes && !*why ? hz : 0;'
mutant $S 'want / 100u * 3u + (first ? NSEC_PER_SEC : 0u)' 'want / 100u * 3u + NSEC_PER_SEC'
mutant $S 'want / 100u * 3u + (first ? NSEC_PER_SEC : 0u)' 'want / 100u * 3u'
mutant $S 'want / 100u * 3u + (first ? NSEC_PER_SEC : 0u)' 'want / 100u * 30u + (first ? NSEC_PER_SEC : 0u)'
# The torch.
mutant $S 'if (!st || !st->lock) return false;
    IOLockLock(st->lock);
    const bool lit = st->mode' 'if (!st || !st->lock || !IOLockTryLock(st->lock)) return false;
    const bool lit = st->mode'
# What ends a trial.
mutant $S '        if (!lit || r.id != r.doing || (hz != kBase && over)) {' '        if (r.id != r.doing || (hz != kBase && over)) {'
mutant $S '        if (!lit || r.id != r.doing || (hz != kBase && over)) {' '        if (!lit || (hz != kBase && over)) {'
mutant $S '        if (!lit || r.id != r.doing || (hz != kBase && over)) {' '        if (!lit || r.id != r.doing) {'
mutant $S '        if (!lit || r.id != r.doing || (hz != kBase && over)) {' '        if (!lit || r.id != r.doing || over) {'
mutant $S '        if (r.step == kRateFirst) {r.step = kRateLong; return 0;}' '        if (r.step == kRateFirst) {r.step = kRateLong; r.until = deadlineIn(kTrialMs); return 0;}'
mutant $S 'else if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {' 'else {'
mutant $S 'else if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {' 'else if (r.want != hz) {'
mutant $S '            if (soon < wait) wait = soon;' ''
mutant $S '                if (st->rate.id != id) continue;' ''
mutant $S '    if (r.id == r.doing) r.want = kBase;' ''
mutant $S '    if (r.id == r.doing) r.want = kBase;' '    r.want = kBase;'
mutant $S '        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    }
    IOLockUnlock(st->lock);
    return err;' '    }
    IOLockUnlock(st->lock);
    return err;'
# The commands, the count, the number.
mutant $S '{144, 2, 50, 0x05}' '{144, 2, 50, 0x06}'
mutant $S '{165, 4, 44, 0x00}' '{165, 4, 50, 0x00}'
mutant $S ' || !dcsShort(st, 0x38, true)' ''
mutant $S '!dcsLong2(st, 0x2f, row.timing, true)' '!dcsLong2(st, 0x2f, row.timing, false)'
mutant $S '!dcsLong2(st, 0x2f, row.timing, true)) why = kWhyCommand;' '!dcsLong2(st, 0x2f, row.timing, true)) why = kWhyNone;'
mutant $S 'else if (!wuji_dpu_rate_set(row.count)) why = kWhyCount;' 'else if (!wuji_dpu_rate_set(row.count) && false) why = kWhyCount;'
mutant $S '        else if (!wuji_dpu_rate_set(row.count)) why = kWhyCount;' ''
mutant $D 'return dpu_rd(i + INTF_TEAR_SYNC) == sync;' 'return true;'
mutant $S '!wuji_dpu_rate_is(rateRow(hz)->count) ? kWhyCount : kWhyNone' 'kWhyNone'
# Back to 120 Hz.
mutant $S '        if (why) {rateWorse(st, why); return 0;}' ''
mutant $S '        if (!lit) {r.t0 = 0; return kIdleMs;}' '        if (!lit) return kIdleMs;'
mutant $S '    if (r.cycled) {rateFault(st, kWhyNone); return;}' ''
mutant $S '    if (r.cycled) {rateFault(st, kWhyNone); return;}' '    if (true) {rateFault(st, kWhyNone); return;}'
mutant $S 'const bool wantOff = st->wantOff || st->cycle;' 'const bool wantOff = st->wantOff;'
mutant $S '            st->cycle = false;          //' '            //'
mutant $S '            if (!over) return kStillMs;' '            return kStillMs;'
mutant $S '    r.good = r.panel = 0;
    r.want' '    r.good = kBase;
    r.want'
# Who is let in.
mutant $S 'if (row != kRates && !(st->rate.allowed & row->bit)) return ENOTSUP;' ''
mutant $S 'if (row != kRates && !(st->rate.allowed & row->bit)) return ENOTSUP;' 'if (row != kRates && !st->rate.allowed) return ENOTSUP;'
mutant $S 'if (row != kRates && wuji_dpout_busy()) return EBUSY;' ''
mutant $S 'st->state != SHENG_DISP_STATE_AWAKE || st->wantOff || st->inSystemSleep || st->held) err = EAGAIN;' 'false) err = EAGAIN;'
mutant $B0 'req->newlen > 4) return EINVAL;
  const int result = SYSCTL_IN(req, text, req->newlen);
  uint32_t hz' 'req->newlen > 5) return EINVAL;
  const int result = SYSCTL_IN(req, text, req->newlen);
  uint32_t hz'
mutant $B0 "    if (text[n] < '0' || text[n] > '9') return EINVAL;
    hz" '    hz'
