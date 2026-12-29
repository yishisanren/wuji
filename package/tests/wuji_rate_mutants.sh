# For wuji_rate_host.sh MUTATE=1: one defect each, all to be caught. mutant <file> <old> <new>
D=WujiDpu.c S=WujiDisplayStandby.cpp P0=WujiDpuPresent.cpp B0=BootDiagExport.c L=WujiBacklight.cpp
# Nothing is on its way when the panel is switched.
mutant $S '        if (!wuji_dpu_still()) why = kWhyMoving;' ''
mutant $S 'if (!st->held && !st->shut && !st->check) (void)wuji_dpu_refresh(true);' 'if (!st->held && !st->check) (void)wuji_dpu_refresh(true);'
mutant $S 'if (!st->held && !st->shut && !st->check) (void)wuji_dpu_refresh(true);' 'const bool go = !st->held && !st->shut; IOLockUnlock(st->lock); if (go) (void)wuji_dpu_refresh(true); IOLockLock(st->lock);'
mutant $S '        (void)wuji_dpu_refresh(false);
        if (!wuji_dpu_still())' '        if (!wuji_dpu_still())'
mutant $S '        st->shut = !wuji_dpu_rate_go() && sent;' '        (void)wuji_dpu_rate_go();'
mutant $S '        st->shut = !wuji_dpu_rate_go() && sent;' '        st->shut = false;'
# 120 Hz first, and the boot's survey before it.
mutant $S '!wuji_dpu_survey_end()) {*run = true; return kSurveyMs;}' '!wuji_dpu_survey_end()) return kSurveyMs;'
mutant $S '    if (survey == 1u || survey == 4u) {   //' '    if ((survey == 1u || survey == 4u) && r.id == r.doing) {   //'
mutant $S '    if (survey == 1u || survey == 4u) {   //' '    if (survey == 1u) {   //'
mutant $P0 '    SURVEY_DONE();' ''
mutant $P0 'SURVEY(mach_absolute_time() < surveyUntil ? 2u : 0u)' 'SURVEY(2u)'
mutant $P0 'SURVEY(mach_absolute_time() < surveyUntil ? 2u : 0u)' 'do {if (!surveyTurns(1u, 2u)) SURVEY(0u);} while (0)'
mutant $P0 'return mach_absolute_time() >= surveyUntil && ' 'return '
mutant $P0 '    SURVEY_BEGIN();' ''
mutant $D '((ar & AUTOREFRESH_EN) ? ar : __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST)) == AUTOREFRESH_EACH' 'true'
mutant $D '((ar & AUTOREFRESH_EN) ? ar : __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST)) == AUTOREFRESH_EACH' 'ar == AUTOREFRESH_EACH'
mutant $D '	__atomic_store_n(&dpu_kept, AUTOREFRESH_EACH, __ATOMIC_SEQ_CST);' ''
mutant $S '            if (hz == kBase && r.sent) rateWorse(st, why);' '            if (false) rateWorse(st, why);'
mutant $S '            if (hz == kBase && r.sent) rateWorse(st, why);' '            if (hz == kBase) rateWorse(st, why);'
mutant $S '            if (hz == kBase && r.sent) rateWorse(st, why);' '            if (r.sent) rateWorse(st, why);'
mutant $S '(r.set != kBase || !wuji_dpu_rate_is(kRates[0].count)) && (why' '(why'
mutant $S 'if ((r.allowed & ~kRates[0].bit) && ' 'if ('
mutant $S 'if ((r.allowed & ~kRates[0].bit) && ' 'if (r.allowed && '
mutant $S ' : r.hz != kBase && r.hz != r.keep && wuji_dpout_busy() ? kWhyBusy : kWhyNone;' ' : kWhyNone;'
mutant $S ' : r.hz != kBase && r.hz != r.keep && wuji_dpout_busy() ? kWhyBusy : kWhyNone;' ' : wuji_dpout_busy() ? kWhyBusy : kWhyNone;'
mutant $D 'return dpu_va && dpu_intf1 && !sc.ready && ' 'return dpu_va && dpu_intf1 && '
mutant $D 'return dpu_va && dpu_intf1 && !sc' 'return dpu_va && !sc'
mutant $D 'return dpu_va && dpu_intf1 ? ' 'return dpu_va ? '
mutant $D '	if (!dpu_va || !dpu_intf1 || sc.ready) {
		return false;
	}
	const uint32_t ar' '	if (!dpu_va || sc.ready) {
		return false;
	}
	const uint32_t ar'
mutant $D '	if (!dpu_va || !dpu_intf1 || sc.ready) {
		return false;
	}
	const uint32_t vd' '	if (!dpu_va || sc.ready) {
		return false;
	}
	const uint32_t vd'
# T288 1: a start that gets lost.
mutant $D '	if (!on) {' '	if (false) {'
mutant $D '	if (!on) {
		__atomic_store_n(&dpu_kept, was, __ATOMIC' '	if (!on) {
		__atomic_store_n(&dpu_kept, AUTOREFRESH_EACH, __ATOMIC'
# T355 3: the same once the clock or the link is changed: read back at every start.
mutant $D 'wuji_dpu_sure && (dpu_rd' 'false && (dpu_rd'
mutant $D 'wuji_dpu_sure && (dpu_rd' '(dpu_rd'
mutant $D 'dpu_rd(i + INTF_TEAR_SYNC) != dpu_sync || ' ''
mutant $D ' || dpu_rd(i + INTF_AUTOREFRESH) != was); n++' '); n++'
mutant $D 'dpu_rd(i + INTF_AUTOREFRESH) != was); n++' '!(dpu_rd(i + INTF_AUTOREFRESH) & AUTOREFRESH_EN)); n++'
mutant $D '				dpu_wr(i + INTF_TEAR_SYNC, dpu_sync);' ''
mutant $D '					dpu_wr(i + INTF_AUTOREFRESH, 0u);   /*' '					/*'
mutant $D 'dpu_sync = sync |= TEAR_EXT_TE;' 'dpu_sync = sync;'
mutant $D 'dpu_sync = sync |= TEAR_EXT_TE;' 'dpu_sync = sync | TEAR_EXT_TE;'
mutant $D '	dpu_sync = sync;
' ''
mutant $D ' | (dpu_kept ? TEAR_EXT_TE : 0u)) & (TEAR' ') & (TEAR'
mutant $D ' | (dpu_kept ? TEAR_EXT_TE : 0u)) & (TEAR' ' | TEAR_EXT_TE) & (TEAR'
mutant $D ' | (wuji_dpu_sure ? TEAR_EXT_TE : 0u)) == sync;' ') == sync;'
mutant $D ' | (wuji_dpu_sure ? TEAR_EXT_TE : 0u)) == sync;' ' | TEAR_EXT_TE) == sync;'
mutant $D '				if (n == 3u) {' '				if (n == 0u) {'
mutant $D '				if (n == 3u) {' '				if (n == 300u) {'
mutant $D '					__atomic_store_n(&dpu_kept, was, __ATOMIC_SEQ_CST);' ''
mutant $D '				dpu_wr(i + INTF_AUTOREFRESH, was);' ''
mutant $D '	const bool on = (dpu_rd(DPU_INTF(1) + INTF_AUTOREFRESH) & AUTOREFRESH_EN) != 0u;' '	const bool on = true;'
mutant $S '        st->shut = !wuji_dpu_rate_go() && sent;' '        (void)wuji_dpu_rate_go(); st->shut = false;'
mutant $S '        st->shut = !wuji_dpu_rate_go() && sent;' '        st->shut = !wuji_dpu_rate_go();'
mutant $S '!wuji_dpu_rate_go() ? kWhyResume : kWhyNone;' '(wuji_dpu_rate_go(), kWhyNone);'
# 2: shut until all of 120 has been sent and has read back.
mutant $S '    if (sent ? !why : order) {' '    if (true) {'
mutant $S '    if (sent ? !why : order) {' '    if (!sent || !why) {'
mutant $S '    if (sent ? !why : order) {' '    if (!why) {'
mutant $S '            if (st->shut) run = true;                   //' '            //'
mutant $S '        if (st->shut || r.set != kBase) {' '        if (r.set != kBase && r.set) {'
mutant $S '    r.step = st->shut || r.set != kBase ? kRateBack : kRateIdle;' '    r.step = r.set && r.set != kBase ? kRateBack : kRateIdle;'
mutant $S '    ++r.lost;
    st->shut = true;' '    ++r.lost;'
mutant $S '    (void)wuji_dpu_refresh(false);   // also' '    // also'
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
mutant $S '    st->shut = true;   // what' '    // what'
mutant $S '    if (__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) r.good = r.panel = 0;' ''
mutant $S '    if (__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) r.good = r.panel = 0;' '    if (__atomic_load_n(&st->unlit, __ATOMIC_ACQUIRE)) r.good = 0;'
mutant $S '        if (!st->shut || !rateOn(st) || r.lights == st->audit.wakes) return kIdleMs;' '        return kIdleMs;'
mutant $S '        if (!st->shut || !rateOn(st) || r.lights == st->audit.wakes) return kIdleMs;' '        if (!st->shut || !rateOn(st)) return kIdleMs;'
mutant $S '        r.step = r.dead ? kRateFault : kRateIdle;' '        r.step = kRateIdle;'
# 4: the survey and the machine's sleep.
mutant $S '    if (survey && survey != 2u) return EAGAIN;' '    if (survey == 1u) return EAGAIN;'
mutant $S '    if (survey && survey != 2u) return EAGAIN;' ''
mutant $S '    if (st->rate.step != kRateIdle || st->rate.id != st->rate.doing || st->moving) {IOLock' '    if (st->rate.step != kRateIdle || st->moving) {IOLock'
mutant $S '    if (st->rate.step != kRateIdle || st->rate.id != st->rate.doing || st->moving) {IOLock' '    if (st->rate.id != st->rate.doing || st->moving) {IOLock'
mutant $S '    if (st->rate.step != kRateIdle || st->rate.id != st->rate.doing || st->moving) {IOLock' '    if ((st->rate.step != kRateIdle && !st->rate.dead) || st->rate.id != st->rate.doing || st->moving) {IOLock'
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
mutant $S 'survey != 2u ? kWhySurvey : kWhyState' 'kWhyState'
mutant $S '!dsiReady() || !survey || survey == 3u) err = ENXIO;' '!dsiReady() || !survey) err = ENXIO;'
mutant $S '!dsiReady() || !survey || survey == 3u) err = ENXIO;' '!dsiReady() || survey == 3u) err = ENXIO;'
# 5: not one look before it is known that there is something to look at.
mutant $S ' (wuji_backlight_dsi0_read(0x4u) & 5u) == 5u;' ' true;'
mutant $S 'if (!lit || !rateReady(st) || !wuji_dpu_rate_ready()) {' 'if (!lit) {'
mutant $S '        *why = !rateReady(st) ? kWhyState : ' '        *why = '
mutant $S '    uint32_t why = rateReady(st) ? kWhyNone : kWhyState;' '    uint32_t why = kWhyNone;'
# 6: nobody wants it any more.
mutant $S '        why = rateDropped(st);' ''
mutant $S ' && !st->wantOff && !st->inSystemSleep && !st->cycle;}' ' && !st->wantOff && !st->cycle;}'
mutant $S 'return !rateLit(st) ? kWhyDark : r.id != r.doing ?' 'return r.id != r.doing ?'
mutant $S 'return !rateLit(st) ? kWhyDark : r.id != r.doing ? kWhyNewer :' 'return !rateLit(st) ? kWhyDark :'
mutant $S '            if ((why = rateSend(st, kBase, false))) rateWorse(st, why);' '            if ((why = rateSend(st, kBase, true))) rateWorse(st, why);'
# 7: the level.
mutant $L '    noteLevel(level, done ? 0u : kGateKept | level);
    IOLockUnlock(gFifo);' '    IOLockUnlock(gFifo);
    noteLevel(level, done ? 0u : kGateKept | level);'
mutant $L '    noteLevel(level, done ? 0u : kGateKept | level);' '    if (done) noteLevel(level, 0u);'
mutant $L '    noteLevel(level, done ? 0u : kGateAsleep | kGateKept | level);' '    noteLevel(level, 0u);'
mutant $L 'gWritten ? (uint32_t)native_backlight_stats[2] & kMaxLevel : kDefaultLevel;' '(uint32_t)native_backlight_stats[2] & kMaxLevel;'
mutant $L 'gWritten ? (uint32_t)native_backlight_stats[2] & kMaxLevel : kDefaultLevel;' 'native_backlight_stats[2] ? (uint32_t)native_backlight_stats[2] & kMaxLevel : kDefaultLevel;'
mutant $L '    } else if (gGate & kGateKept) level = gGate & kMaxLevel;' '    }'
mutant $L '    const bool done = level == shown || kickLevel(level);' '    const bool done = lit || kickLevel(level);'
mutant $L '    gGate |= kGateAsleep;' '    gGate = kGateAsleep;'
mutant $L '    gGate &= ~kGateAsleep;' ''
mutant $S '        else if (!wuji_backlight_panel_open(kAgain)) why = kWhyCommand;' '        else if ((void)wuji_backlight_panel_open(kAgain), false) why = kWhyCommand;'
mutant $S '    if (!wuji_backlight_panel_open(level)) return false;' '    (void)wuji_backlight_panel_open(level);'
mutant $S '    if (!ok) wuji_backlight_panel_give_up();' ''
mutant $S '        (void)wuji_backlight_panel_sleep();   //' '        //'
mutant $S '    wuji_backlight_panel_give_up();
    st->shut' '    st->shut'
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
mutant $S '        if (r.step == kRateFirst && r.hz != r.keep) {r.step = kRateLong; return 0;}' '        if (r.step == kRateFirst && r.hz != r.keep) {r.step = kRateLong; r.until = deadlineIn(kTrialMs); return 0;}'
mutant $S '        if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {' '        if (true) {'
mutant $S '        if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {' '        if (r.want != hz) {'
mutant $S '            if (soon < wait) wait = soon;' ''
mutant $S 'if (st->rate.id != id || ' 'if ('
mutant $S '    if (r.id == r.doing) r.want = kBase;' ''
mutant $S '    if (r.id == r.doing) r.want = kBase;' '    r.want = kBase;'
mutant $S '            thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
        }
    }
    IOLockUnlock(st->lock);
    return err;' '        }
    }
    IOLockUnlock(st->lock);
    return err;'
# The commands, the count, the number.
mutant $S '{144, 2, 50, 0, 0x05}' '{144, 2, 50, 0, 0x06}'
mutant $S '{165, 4, 44, 404000, 0x00}' '{165, 4, 50, 404000, 0x00}'
mutant $S ' || !dcsShort(st, 0x38, true)' ''
mutant $S '!dcsLong2(st, 0x2f, row.timing, true)' '!dcsLong2(st, 0x2f, row.timing, false)'
mutant $S '!dcsLong2(st, 0x2f, row.timing, true)) why = kWhyCommand;' '!dcsLong2(st, 0x2f, row.timing, true)) why = kWhyNone;'
mutant $S 'else if (!wuji_dpu_rate_set(row.count)) why = kWhyCount;' 'else if (!wuji_dpu_rate_set(row.count) && false) why = kWhyCount;'
mutant $S '        else if (!wuji_dpu_rate_set(row.count)) why = kWhyCount;' ''
mutant $D 'return (dpu_rd(i + INTF_TEAR_SYNC) | (wuji_dpu_sure ? TEAR_EXT_TE : 0u)) == sync;' 'return true;'
mutant $S '!wuji_dpu_rate_is(rateRow(hz)->count) ? kWhyCount : kWhyNone' 'kWhyNone'
# Back to 120 Hz.
mutant $S '        if (why) {rateWorse(st, why); return 0;}' ''
mutant $S '            r.t0 = 0;
            if (r.allowed' '            if (r.allowed'
mutant $S '    if (r.cycled) {rateFault(st, kWhyNone); return;}' ''
mutant $S '    if (r.cycled) {rateFault(st, kWhyNone); return;}' '    if (true) {rateFault(st, kWhyNone); return;}'
mutant $S 'const bool wantOff = st->cycle || (' 'const bool wantOff = ('
mutant $S '            st->cycle = false;          //' '            //'
mutant $S '            if (!over) return kStillMs;' '            return kStillMs;'
mutant $S 'r.sent = true; r.good = r.panel = 0; r.set' 'r.sent = true; r.set'
mutant $S '    if (why) r.good = r.panel = 0;' ''
mutant $S '    if (why) r.good = r.panel = 0;' '    if (why) r.good = 0;'
# Who is let in.
mutant $S '(row != kRates && !(st->rate.allowed & row->bit)) || ' ''
mutant $S '(row != kRates && !(st->rate.allowed & row->bit)) || ' '(row != kRates && !st->rate.allowed) || '
mutant $S 'if ((link || row != kRates) && wuji_dpout_busy()) return EBUSY;' 'if (link && wuji_dpout_busy()) return EBUSY;'
mutant $S 'st->state != SHENG_DISP_STATE_AWAKE || st->wantOff || st->inSystemSleep || st->held) err = EAGAIN;' 'false) err = EAGAIN;'
mutant $B0 'req->newlen > 5) return EINVAL;' 'req->newlen > 6) return EINVAL;'
mutant $B0 'req->newlen > 5) return EINVAL;' 'req->newlen > 4) return EINVAL;'
mutant $B0 "    if (text[n] < '0' || text[n] > '9') return EINVAL;
    hz" '    hz'
# The rate that System Settings has chosen (wuji-rates + 32).
mutant $S '    if (why && why != kWhyDark && why != kWhyNewer && why != kWhyBusy && r.hz == r.keep) r.keep = kBase;' ''
mutant $S 'why && why != kWhyDark && why != kWhyNewer && why != kWhyBusy && r.hz == r.keep' 'why && why != kWhyNewer && why != kWhyBusy && r.hz == r.keep'
mutant $S 'why && why != kWhyDark && why != kWhyNewer && why != kWhyBusy && r.hz == r.keep' 'why && why != kWhyDark && why != kWhyBusy && r.hz == r.keep'
mutant $S 'why && why != kWhyDark && why != kWhyNewer && why != kWhyBusy && r.hz == r.keep' 'why && why != kWhyDark && why != kWhyNewer && why != kWhyBusy'
mutant $S 'r.want = lit && (survey ||' 'r.want = (survey ||'
mutant $S 'r.want = lit && (survey || msSince(0) > kSurveyBeginsMs) && !rateBlocked(r) ? r.keep : kBase;' 'r.want = kBase;'
mutant $S 'lit && (survey || msSince(0) > kSurveyBeginsMs) &&' 'lit &&'
mutant $S 'lit && (survey || msSince(0) > kSurveyBeginsMs) &&' 'lit && survey &&'
mutant $S 'if (r.id == r.doing || !r.want) {' 'if (r.id == r.doing) {'
mutant $S '            if (!r.want) r.why = kWhyNone;     // of the choice before' ''
mutant $S 'if (!r.want) r.why = kWhyNone;' 'r.why = kWhyNone;'
mutant $S '        } else r.sent = false;' '        }
        r.sent = false;'
mutant $S '        if (r.hz == kBase && r.set != kBase) {r.step = kRateBack; return 0;}' ''
mutant $S '(r.set != kBase || !wuji_dpu_rate_is(kRates[0].count))' '!wuji_dpu_rate_is(kRates[0].count)'
mutant $S 'if (r.step == kRateFirst && r.hz != r.keep) {' 'if (r.step == kRateFirst) {'
mutant $S '        if (r.step == kRateFirst) {r.step = kRateIdle; return 0;}   // it stays' ''
mutant $S '            if (r.allowed & kOffered) r.step = kRateIdle;' ''
mutant $S 'if (!lit && !rateMends(r)) {' 'if (!lit) {'
mutant $S '(st->wantOff && !rateMends(st->rate))' 'st->wantOff'
mutant $S 'r.step == kRateBack && r.cycled;}' 'r.step == kRateBack;}'
mutant $S 'return (r.allowed & kOffered) && r.step == kRateBack && r.cycled;' 'return r.step == kRateBack && r.cycled;'
mutant $S 'if (!rateOn(st)) {r.t0 = 0; return kIdleMs;}' 'if (!rateOn(st)) return kIdleMs;'
mutant $S '    r.keep = kBase;   // else each darkness would come to this' ''
mutant $S '(st->rate.step != kRateIdle || st->rate.set != kBase || st->shut)) err = EIO;' 'false) err = EIO;'
mutant $S '        else if (hz == kBase) r.keep = kBase;' ''
mutant $S 'why != kWhyNewer && why != kWhyBusy && r.hz' 'why != kWhyNewer && r.hz'
mutant $S 'r.hz != kBase && r.hz != r.keep && wuji_dpout_busy()' 'r.hz != kBase && wuji_dpout_busy()'
mutant $S '(allowed & kOffered) && (allowed & kRates[index].bit)' '(allowed & kRates[index].bit)'
mutant $S '(allowed & kOffered) && (allowed & kRates[index].bit)' '(allowed & kOffered)'
mutant $S 'return index < sizeof kRates / sizeof *kRates && ' 'return '
mutant $S 'if (!st || !st->lock || !rateRow(hz)) return;' 'if (!st || !st->lock) return;'
mutant $S '    r.want = 0;' '    r.want = hz;'
mutant $S '    r.want = 0;' ''
mutant $S '    r.want = 0;
    ++r.id;' '    r.want = 0;'
mutant $S '    r.want = 0;
    ++r.id;
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));' '    r.want = 0;
    ++r.id;'
mutant $S 'r.want ? r.want : r.keep, r.set' 'r.want, r.set'
mutant $S 'st->rate.want = st->rate.keep = st->rate.set = kBase;' 'st->rate.want = st->rate.set = kBase;'
# The MDP clock (WujiMdpClock.c): only while neither display takes anything, the voltage first and last, and nothing before somebody asks.
M=WujiMdpClock.c FIRST=mdp
mutant $S '            if (mdpStep(st)) continue;' ''
mutant $S '    const bool still = wuji_dpu_still();
    (void)wuji_mdp_change(still);' '    const bool still = true;
    (void)wuji_mdp_change(still);'
mutant $S '    st->shut = st->moving = true;
    IOLockUnlock(st->lock);
    (void)wuji_dpu_refresh(false);
    const bool still' '    st->moving = true;
    IOLockUnlock(st->lock);
    (void)wuji_dpu_refresh(false);
    const bool still'
mutant $S '    st->shut = st->moving = true;
    IOLockUnlock(st->lock);
    (void)wuji_dpu_refresh(false);
    const bool still' '    st->shut = st->moving = true;
    IOLockUnlock(st->lock);
    const bool still'
mutant $S '    st->rate.t0 = 0;                            // a measurement' '    // a measurement'
mutant $S 'if (shut || st->held || (!slow && wuji_dpu_rate_go())) wuji_mdp_told(true);' 'if (shut || st->held || (!slow && wuji_dpu_refresh(true))) wuji_mdp_told(true);'
mutant $S 'if (shut || st->held || (!slow && wuji_dpu_rate_go())) wuji_mdp_told(true);' 'if (shut || (!slow && wuji_dpu_rate_go())) wuji_mdp_told(true);'
mutant $S 'if (shut || st->held || (!slow && wuji_dpu_rate_go())) wuji_mdp_told(true);' 'if (st->held || (!slow && wuji_dpu_rate_go())) wuji_mdp_told(true);'
mutant $S 'if (shut || st->held || (!slow && wuji_dpu_rate_go())) wuji_mdp_told(true);' 'wuji_mdp_told(true); if (shut || st->held || (!slow && wuji_dpu_rate_go())) ;'
mutant $S 'do not go on");
        rateAgain(st);' 'do not go on");'
mutant $S '(!slow && wuji_dpu_rate_go())' 'wuji_dpu_rate_go()'
mutant $S 'slow = st->rate.set > kBase && (wuji_mdp_state() & 0xffffu) <' 'slow = st->rate.set > kBase && (wuji_mdp_state() & 0xffffu) <='
mutant $S '    if (st->shut && st->rate.step == kRateBack) return false;' ''
mutant $S '    wuji_dpu_sure = true;
    const bool shut' '    const bool shut'
mutant $S '    st->shut = shut;' '    st->shut = false;'
mutant $S 'if (!rateReady(st)) {(void)wuji_mdp' 'if (false) {(void)wuji_mdp'
mutant $S '{(void)wuji_mdp_change(false); wuji_mdp_told(false); return false;}' 'return false;'
mutant $S 'wuji_mdp_told(false); return false;}' 'wuji_mdp_told(true); return false;}'
mutant $S 'wuji_mdp_told(false); return false;}' 'return false;}'
mutant $S '    ++st->looks;
    thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));' '    ++st->looks;'
mutant $S ' || st->looks != looks) continue;' ') continue;'
mutant $S ' || st->moving) {IOLock' ') {IOLock'
mutant $M '	if (!m && kHz <= 337000u) {
		return 0;
	}' ''
mutant $M '	if (kHz > steps[MdpFastest].khz) {
		return ERANGE;
	}' ''
mutant $M '	if ((unsigned)who >= MdpUsers) {
		return EINVAL;
	}' ''
mutant $M 'return more || (less && !wuji_dpout_busy());' 'return more || less;'
mutant $M '!m->stuck && (!m->error || m->up) && steps' '!m->stuck && steps'
mutant $M '!m->stuck && (!m->error || m->up) && steps' '!m->stuck && !m->error && steps'
mutant $M '!m->stuck && (!m->error || m->up) && steps' '(!m->error || m->up) && steps'
mutant $M '	if (!still || (busy && !m->ask && need > m->khz)) {' '	if (!still) {'
mutant $M '	if (!still || (busy && !m->ask && need > m->khz)) {' '	if (busy && !m->ask && need > m->khz) {'
mutant $M '	} else if (m->ask || !busy) {' '	} else {'
mutant $M '		if (!m->answer) {
			m->want[MdpExternal] = m->ask;
		}' '		m->want[MdpExternal] = m->ask;'
mutant $M 'if (m->ask && m->ask == m->served) {' 'if (m->ask) {'
mutant $M '		m->open = m->open || still;
' ''
mutant $M '		m->open = m->open || still;' '		m->open = true;'
mutant $M '		m->open = m->open || still;' '		m->open = still;'
mutant $M '	m->open = m->open && !going;' '	m->open = false;'
mutant $M '	m->open = m->open && !going;' ''
# T355 4: an update that does not end.
mutant $M '	if (m->stuck) {
		return ETIMEDOUT;
	}' ''
mutant $M '	m->stuck = err == ETIMEDOUT;' ''
mutant $M '	m->stuck = err == ETIMEDOUT;' '	m->stuck = err != 0;'
mutant $M 'return mdp_now(m) == to ? 0 : runs ? ETIMEDOUT : EIO;' 'return runs ? ETIMEDOUT : mdp_now(m) == to ? 0 : EIO;'
mutant $M 'return mdp_now(m) == to ? 0 : runs ? ETIMEDOUT : EIO;' '(void)runs; return mdp_now(m) == to ? 0 : mdp_rd(m, MDP_CMD) & 1u ? ETIMEDOUT : EIO;'
mutant $M 'runs ? ETIMEDOUT : EIO;' 'runs ? EIO : EIO;'
mutant $M 'runs ? ETIMEDOUT : EIO;' 'runs ? ETIMEDOUT : ETIMEDOUT;'
mutant $M '	if (!err || (m->stuck && next < at)) {' '	if (!err) {'
mutant $M '	if (!err || (m->stuck && next < at)) {' '	if (!err || next < at) {'
mutant $M '	if (!err || (m->stuck && next < at)) {' '	if (true) {'
mutant $M 'if (who == MdpExternal && more && m->stuck) {' 'if (false) {'
mutant $M 'if (who == MdpExternal && more && m->stuck) {' 'if (who == MdpExternal && m->stuck) {'
mutant $M 'int goal = err ? from : to; at' 'int goal = to; at'
mutant $M '	if (steps[to].level > m->level) {' '	if (false) {'
mutant $M '	if (steps[to].level > m->level) {' '	if (steps[to].level && !m->level) {'
mutant $M 'if (!err || err == ETIMEDOUT) {' 'if (!err) {'
mutant $M '		m->khz = steps[next].khz;' ''
mutant $M '	m->khz = steps[from].khz;
' ''
mutant $M 'mdp_rd(m, MDP_CMD) | 1u);' '1u);'
mutant $M 'define MDP_ENDS_US  20000u' 'define MDP_ENDS_US  15000u'
mutant $M 'define MDP_ENDS_US  20000u' 'define MDP_ENDS_US  500u'
mutant $M 'define MDP_ENDS_US  20000u' 'define MDP_ENDS_US  60000u'
mutant $M '	if (from < 0) {' '	if (false) {'
mutant $M '(mdp_rd(m, MDP_CMD) & MDP_BUSY) || (cfg' '(mdp_rd(m, MDP_CMD) & 1u) || (cfg'
mutant $M '(mdp_rd(m, MDP_CMD) & MDP_BUSY) || (cfg' '(mdp_rd(m, MDP_CMD) >> 31) || (cfg'
mutant $M ' || !(mode >> 31) || ' ' || '
mutant $M '? EBUSY : ENXIO' '? ENXIO : ENXIO'
mutant $M '	if (level < m->level || (!level && m->voted)) {' '	if (false) {'
mutant $M '	if (level < m->level || (!level && m->voted)) {' '	if (level < m->level) {'
mutant $M 'const int left = wuji_rpmh_vote(RpmhDisplay, "mmcx.lvl", level);' 'const int left = wuji_rpmh_vote(RpmhDisplay, "mmcx.lvl", 0);'
mutant $M 'm->voted = level || left;' 'm->voted = level != 0u; (void)left;'
mutant $M '{404400u, UINT32_MAX' '{404000u, UINT32_MAX'
mutant $M '(kHz > 337000u && (!m->level || m->error || m->open))' 'false'
# T441: the two highest: PLL0 at another rate, by 3 all the while, the way to the memory with it, and back to where it was if it does not go.
mutant $M '{600000u, 320u' '{600000u, 0u'
mutant $M '{650000u, 384u' '{650000u, 320u'
mutant $M '93u, 0xc000u' '94u, 0xc000u'
mutant $M '101u, 0x9000u' '101u, 0xa000u'
mutant $M 'steps[at].l == steps[goal].l || steps[at].field == steps[goal].field ? goal : MdpSlowest;' 'goal;'
mutant $M '(mdp_rd(m, 0x10) & ~0xffffu) | steps[to].l' 'steps[to].l'
mutant $M '	mdp_wr(m, 0x14, steps[to].alpha);' ''
mutant $M '	mdp_wr(m, 0, mdp_rd(m, 0) | 1u << 14);' ''
mutant $M '	mdp_wr(m, 0, mdp_rd(m, 0) & ~(1u << 14));' ''
mutant $M '	while (!(mdp_rd(m, 0) >> 31) && *us < MDP_LOCK_US) {' '	while (false) {'
mutant $M 'define MDP_LOCK_US  1500u' 'define MDP_LOCK_US  500u'
mutant $M 'return taken && mdp_now(m) == to ? 0 : EIO;' '(void)taken; return mdp_now(m) == to ? 0 : EIO;'
# Its review, T459: what a failure leaves: back where it came from, khz never above what is there, and no vote for more than it runs at.
mutant $M 'if (err == EIO && (lock ? mdp_relock(m, at, &back) : mdp_divide(m, at, &back))) {' 'if (false) {'
mutant $M 'if (err == EIO && (lock ? mdp_relock(m, at, &back) : mdp_divide(m, at, &back))) {' 'if (err == EIO && lock && mdp_relock(m, at, &back)) {'
mutant $M 'if (err == EIO && (lock ? mdp_relock(m, at, &back) : mdp_divide(m, at, &back))) {' 'if (err == EIO && !lock && mdp_divide(m, at, &back)) {'
mutant $M 'goal = m->stuck || (e && err) ? at : e ? from : goal;' 'goal = m->stuck || e ? at : goal;'
mutant $M 'goal = m->stuck || (e && err) ? at : e ? from : goal;' 'goal = m->stuck ? at : e ? from : goal;'
mutant $M 'most = at > next ? at : next;' 'most = next;'
mutant $M 'most = at > next ? at : next;' 'most = at;'
mutant $M 'at = e ? at : next;' 'at = next;'
mutant $M 'err = err ? err : e;' 'err = e;'
mutant $M '	most = m->stuck ? most : at;
' ''
mutant $M '	if (level < m->level || (!level && m->voted)) {' '	if (!err && (level < m->level || (!level && m->voted))) {'
mutant $M '	if (most < MdpWide && m->wide) {' '	if (!err && most < MdpWide && m->wide) {'
mutant $M 'return m->stuck ? ETIMEDOUT : err;' 'return err;'
mutant $M 'm->up = to > from;' 'm->up = true;'
mutant $M '	m->up = false;
' ''
mutant $M 'less = who == MdpExternal && kHz && !more && mdp_less(m);' 'less = false;'
mutant $M 'less = who == MdpExternal && kHz && !more && mdp_less(m);' 'less = who == MdpExternal && !more && mdp_less(m);'
mutant $M '			return more ? err : 0;' '			return err;'
mutant $M '	if (!err && to >= MdpWide) {' '	if (false) {'
mutant $M ' || (err = wuji_rpmh_vote(RpmhDisplay, "MC0", UINT32_MAX)));' ');'
mutant $M '		m->wide = true;' ''
mutant $M '	if (most < MdpWide && m->wide) {' '	if (false) {'
mutant $M '	if (most < MdpWide && m->wide) {' '	if (m->wide) {'
mutant $M 'm->wide = wuji_rpmh_vote(RpmhDisplay, "SH0", 0) || left;' 'm->wide = left;'
mutant $M 'm->error || m->open));' 'm->error));'
mutant $M 'm->error || m->open));' 'm->open));'
mutant $M '			m->want[who] = was;' ''
mutant $M '		if (over) {
			m->ask = 0;
		}' ''
mutant $M '		err = done ? m->answer : EAGAIN;' '		err = m->answer;'
mutant $M '		need = m->want[u] > need ? m->want[u] : need;' '		need = m->want[u];'
mutant $M '		}
		return more ? err : 0;' '		}
		return err;'
# How the transfers go: periods, not tear effects, and nothing timed that was not seen at both ends.
FIRST=pace
mutant $D '(last - first) / apart : 0u' '(last - first) / p[0] : 0u'
mutant $D '(last - first) / apart : 0u' '(last - last) + PACE_US / p[0] : 0u'
mutant $D '				if (sharp && !first) {' '				if (!first) {'
mutant $D '				} else if (sharp) {' '				} else {'
mutant $D '					before = p[0];' ''
mutant $D '				p[2] += sharp;
				sum += sharp ? at - begun : 0u;' '				p[2]++;
				sum += at - begun;'
mutant $D '				pair = sharp;' '				pair = true;'
mutant $D '			if (pair && (!busy1 || sent1 < sent)) {' '			if (pair && !busy1) {'
mutant $D '!end || gap >= 5000u' '!end'
mutant $D 'gap = pace_us(t0) - was;' 'gap = at - was;'
mutant $D '3u * PACE_US' 'at + PACE_US'
mutant $D '			p[4] = wuji_dpu_transfers();' ''
# The panel's link: when it is changed, who has to wait, and what becomes of it when anything goes wrong.
FIRST=link
# Whether its clocks run at all: each of the six.
mutant WujiDsiLink.c 'return (phy_rd(PLL_LOCK) & 1u) && ' 'return '
mutant WujiDsiLink.c '(cc_rd(BYTE_CMD) | cc_rd(PIXEL_CMD) | ' '(cc_rd(PIXEL_CMD) | '
mutant WujiDsiLink.c 'cc_rd(PIXEL_CMD) | cc_rd(BYTE_BRANCH) | ' 'cc_rd(BYTE_BRANCH) | '
mutant WujiDsiLink.c ' | cc_rd(BYTE_BRANCH) | cc_rd(INTF_BRANCH)' ' | cc_rd(INTF_BRANCH)'
mutant WujiDsiLink.c ' | cc_rd(INTF_BRANCH) | cc_rd(PIXEL_BRANCH)' ' | cc_rd(PIXEL_BRANCH)'
mutant WujiDsiLink.c ' | cc_rd(PIXEL_BRANCH)) >> 31' ') >> 31'
mutant WujiDsiLink.c '(cc_rd(BYTE_BRANCH) & cc_rd(INTF_BRANCH) & ' '(cc_rd(INTF_BRANCH) & '
mutant WujiDsiLink.c ' & cc_rd(INTF_BRANCH) & cc_rd(PIXEL_BRANCH)' ' & cc_rd(PIXEL_BRANCH)'
mutant WujiDsiLink.c ' & cc_rd(PIXEL_BRANCH) & 1u' ' & 1u'
mutant $S '    (void)wuji_dpu_refresh(false);
    const bool kept' '    const bool kept'
mutant $S 'const bool kept = wuji_backlight_panel_sleep();' 'const bool kept = true;'
mutant $S 'return kept && wuji_dpu_still() && wuji_link_quiet();' 'return kept && wuji_link_quiet();'
mutant $S 'return kept && wuji_dpu_still() && wuji_link_quiet();' 'return kept && wuji_dpu_still();'
mutant $S '    (void)wuji_link_errors(seen, false);
    (void)wuji_link_errors(seen, true);
' ''
mutant $S ' && wuji_link_rate() == mbps && wuji_backlight_panel_open(kAgain);' ' && wuji_link_rate() == mbps;'
mutant $S ' && wuji_backlight_panel_open(kAgain);' ' && (wuji_backlight_panel_open(kAgain), true);'
mutant $S '    (void)wuji_link_errors(seen, false);
    (void)wuji_link_errors(seen, true);
    IOLockLock(st->lock);' '    (void)wuji_link_errors(seen, false);
    (void)wuji_link_errors(seen, true);
    if (!wuji_backlight_panel_open(kAgain)) return false;
    IOLockLock(st->lock);'
mutant $S 'return !why && (!fast ||' 'return (!fast ||'
mutant $S '(!fast || (paceIs' '((paceIs'
mutant $S '(!fast || (paceIs(p[1], kBase) && ' '(!fast || ('
mutant $S 'p[3] && p[3] <= kPictureUs))' 'p[3] <= kPictureUs))'
mutant $S 'p[3] && p[3] <= kPictureUs))' 'p[3]))'
mutant $S '           !wuji_link_errors(seen, false) && wuji_link_rate() == mbps &&' '           wuji_link_rate() == mbps &&'
mutant $S '           !wuji_link_errors(seen, false) && wuji_link_rate() == mbps &&' '           !wuji_link_errors(seen, false) &&'
mutant $S '        if (!wuji_link_runs()) return false;
' ''
mutant $S 'n < 5 && fast && !why && (!p[1] || !p[3]); ++n' 'n < 1 && fast && !why; ++n'
mutant $S '    if (!linkStop()) return wuji_link_runs() ? from : 0;' '    (void)linkStop();'
mutant $S '    if (!linkStop()) return wuji_link_runs() ? from : 0;' '    if (!linkStop()) return from;'
mutant $S 'if (wuji_link_rate() != from) return wuji_link_runs() ? kLinkOdd : 0;' ''
mutant $S 'if (wuji_link_rate() != from) return wuji_link_runs() ? kLinkOdd : 0;' 'if (!wuji_link_rate()) return wuji_link_runs() ? kLinkOdd : 0;'
mutant $S 'if (wuji_link_rate() != from) return wuji_link_runs() ? kLinkOdd : 0;' 'if (wuji_link_rate() != from) return kLinkOdd;'
mutant $S '        if (!wuji_link_runs()) return 0;
' ''
# not one: linkLost closes the gate itself although every way to it has it closed by now
mutant $S '    *again = false;
' ''
mutant $S 'if (linkWorks(st, to, seen)) return to;' 'return to;'
mutant $S 'err = linkStop() && !wuji_link_switch(from) ? EIO : EFAULT;' 'err = !wuji_link_switch(from) ? EIO : EFAULT;'
mutant $S 'err = linkStop() && !wuji_link_switch(from) ? EIO : EFAULT;' 'err = linkStop() ? EIO : EFAULT;'
mutant $S 'err = linkStop() && !wuji_link_switch(from) ? EIO : EFAULT;' 'err = EFAULT;'
mutant $S '    if (err != EIO) return 0;' ''
mutant $S 'if (linkWorks(st, from, seen)) return from;' 'return from;'
mutant $S 'if (linkWorks(st, from, seen)) return from;
    if (wuji_link_runs()) (void)linkStop();' 'if (linkWorks(st, from, seen)) return from;'
mutant $S '    if (wuji_link_runs()) (void)linkStop();' '    (void)linkStop();'
mutant $S 'st->lost = st->shut = true;' 'st->shut = true;'
mutant $S 'st->lost = st->shut = true;' 'st->lost = true;'
mutant $S '    __atomic_store_n(&st->unlit, true, __ATOMIC_RELEASE);
    st->state = SHENG_DISP_STATE_FAULTED;
    __atomic_store_n(&st->waitNeeded' '    st->state = SHENG_DISP_STATE_FAULTED;
    __atomic_store_n(&st->waitNeeded'
mutant $S '    st->state = SHENG_DISP_STATE_FAULTED;
    __atomic_store_n(&st->waitNeeded, 0u, __ATOMIC_RELEASE);' '    __atomic_store_n(&st->waitNeeded, 0u, __ATOMIC_RELEASE);'
mutant $S 'if (from == to || r.set != kBase ||' 'if (from == to ||'
mutant $S 'r.set != kBase || st->mode < SHENG_DISP_MODE_SOFT ||' 'r.set != kBase ||'
mutant $S 'st->held || st->frozen || !rateLit(st) || !rateReady(st) ||' 'st->held || st->frozen || !rateReady(st) ||'
mutant $S 'st->held || st->frozen || !rateLit(st) || !rateReady(st) ||' 'st->held || st->frozen || !rateLit(st) ||'
mutant $S '!wuji_dpu_rate_ready() || wuji_dpout_busy()) return false;
    if (from &&' '!wuji_dpu_rate_ready()) return false;
    if (from &&'
mutant $S 'if (from && !wuji_dpu_rate_is(kRates[0].count)) {' 'if (false) {'
mutant $S '    st->moving = true;
    st->shut = from != 0; ' '    st->shut = from != 0; '
mutant $S '    st->shut = from != 0;  ' '    st->shut = false;  '
mutant $S '    st->shut = from != 0;  ' '    st->shut = true;  '
mutant $S 'const bool have = from && !wuji_clocks_take(kQuiesceMs);' 'const bool have = from && (wuji_clocks_take(kQuiesceMs) || true);'
mutant $S 'tried = rateLit(st) && r.linkWant == to && !wuji_dpout_busy();' 'tried = r.linkWant == to && !wuji_dpout_busy();'
mutant $S 'tried = rateLit(st) && r.linkWant == to && !wuji_dpout_busy();' 'tried = rateLit(st) && r.linkWant == to;'
mutant $S 'if (!went) WUJI_LOG("wuji panel rate: no watchdog, so the link stays as it is\n");
        else if (from)' 'if (from)'
mutant $S 'went = !boot_reset_guard(BR_GUARD_LINK, 60);' 'went = !from || !boot_reset_guard(BR_GUARD_LINK, 60);'
mutant $S 'went = !boot_reset_guard(BR_GUARD_LINK, 60);' '(void)boot_reset_guard(BR_GUARD_LINK, 60); went = true;'
mutant $S 'else if (!(is = wuji_link_rate())) is = kLinkOdd;' 'else is = wuji_link_rate();'
mutant $S '        (void)boot_reset_guard(BR_GUARD_LINK, 0);' ''
mutant $S '        (void)boot_reset_guard(BR_GUARD_LINK, 0);' '        if (from) (void)boot_reset_guard(BR_GUARD_LINK, 0);'
mutant $S '    if (have) wuji_clocks_give();' ''
mutant $S 'if (from && !is) {linkLost(st); return true;}' ''
mutant $S '    st->moving = st->shut = false;' '    st->shut = false;'
mutant $S '    st->moving = st->shut = false;' '    st->moving = false;'
mutant $S 'if (went && from) r.good' 'if (tried && from) r.good'
mutant $S 'if (went && from) r.good' 'if (went) r.good'
mutant $S 'if (went && from) r.good' 'if (false) r.good'
mutant $S 'if (is == kLinkOdd || (tried && is == from)) r.linkWant = is;' ''
mutant $S 'if (is == kLinkOdd || (tried && is == from)) r.linkWant = is;' 'if (tried && is == from) r.linkWant = is;'
mutant $S 'if (is == kLinkOdd || (tried && is == from)) r.linkWant = is;' 'if (is == kLinkOdd || is == from) r.linkWant = is;'
mutant $S 'if (is == kLinkOdd || (tried && is == from)) r.linkWant = is;' 'if (is == kLinkOdd) r.linkWant = is;'
mutant $S 'if (is == kLinkOdd || (tried && is == from)) r.linkWant = is;' 'r.linkWant = is;'
mutant $S '    else (void)wuji_dpu_refresh(true);            // a frame that was not let in' '    //'
mutant $S '    if (again) rateAgain(st);
    else (void)' '    (void)'
mutant $S '    st->shut = true;
    st->rate.cycled = false;' '    st->rate.cycled = false;'
mutant $S '    st->rate.cycled = false;
    st->rate.step = kRateBack;' '    st->rate.step = kRateBack;'
mutant $S 'wuji_dpu_sure = true;}' '}'
mutant $S 'const bool same = wuji_link_rate() == st->rate.link;' 'const bool same = wuji_link_rate() != 0;'
mutant $S 'const bool same = wuji_link_rate() == st->rate.link;' 'const bool same = true;'
mutant $S '    if (st->held) return;                         // it' '    //'
mutant $S '    else if (!st->shut) (void)wuji_dpu_refresh(true);
}' '}'
mutant $S '            if (st->check && !st->held) {linkCheck(st); continue;}' ''
mutant $S '            if (st->check && !st->held) {linkCheck(st); continue;}' '            if (st->check) {linkCheck(st); continue;}'
mutant $S '&& !st->check) (void)' ') (void)'
mutant $S '    st->check = st->rate.link > kLinkOdd;' ''
mutant $S '    st->check = st->rate.link > kLinkOdd;' '    st->check = true;'
mutant $S 'st->rate.id != st->rate.doing || st->moving) {' 'st->rate.id != st->rate.doing) {'
mutant $S 'dsiReady() && linkKnown(st) && (' 'dsiReady() && ('
mutant $S 'if (linkKnown(st)) st->transfers' 'st->transfers'
mutant $S 'if (a.mmio_ready && linkKnown(st)) {' 'if (a.mmio_ready) {'
mutant $S 'return !st->moving && !st->lost && !st->check && !st->still;' 'return !st->lost && !st->check && !st->still;'
mutant $S 'return !st->moving && !st->lost && !st->check && !st->still;' 'return !st->moving && !st->check && !st->still;'
mutant $S 'return !st->moving && !st->lost && !st->check && !st->still;' 'return !st->moving && !st->lost && !st->still;'
mutant $S 'return !st->moving && !st->lost && !st->check && !st->still;' 'return !st->moving && !st->lost && !st->check;'
mutant $S '    if (st->lost) {IOLockUnlock(st->lock); return -3;}' ''
mutant $S 'r.link == kLinkFast && r.linkWant == kLinkFast' 'r.link == kLinkFast'
mutant $S 'row.hz > kBase && !linkFast(r) ? kWhyLink' 'row.hz > kRates[1].hz && !linkFast(r) ? kWhyLink'
mutant $S 'else if (hz > kBase && !linkFast(r)) err' 'else if (false) err'
mutant $S 'r.linkWant == kLinkFast ? EAGAIN : ENOTSUP;' 'ENOTSUP;'
mutant $S 'else if (link && r.link == kLinkOdd) err = ENXIO;' ''
mutant $S 'if ((link || row != kRates) && wuji_dpout_busy())' 'if (row != kRates && wuji_dpout_busy())'
mutant $S ' || (link && !(st->rate.allowed & kLink))' ''
mutant $S ' && (kRates[index].hz <= kBase || (allowed & kLink))' ''
mutant $S 'const uint32_t why = r.why ? r.why : rateBlocked(r);' 'const uint32_t why = r.why;'
mutant $S 'if ((r.allowed & kLink) && n > 0' 'if (n > 0'
mutant $S 'paceIs(r.pace[1], hz)) {*why' 'false) {*why'
# What waits longer in the dark.
FIRST=naps
mutant $S '    if (!wuji_dark(bit)) clear_wait(current_thread(), THREAD_AWAKENED);   // over since the look above
' ''
mutant $S '    thread_wakeup((event_t)&wuji_idle);
' ''
mutant $S '    wuji_sns_look();
' ''
mutant $S '    wuji_idle_look();
}
#else' '}
#else'
mutant $S 'THREAD_UNINT, dark, NSEC_PER_MSEC' 'THREAD_UNINT, lit, NSEC_PER_MSEC'
mutant $S 'if (!wuji_dark(bit)) {IOSleep(lit); return;}' 'if (!wuji_dark(bit)) {IOSleep(dark); return;}'
mutant $S '__ATOMIC_ACQUIRE) & 1u) && (__atomic_load_n(&wuji_idle' '__ATOMIC_ACQUIRE) & 1u) || (__atomic_load_n(&wuji_idle'
mutant $S '__ATOMIC_ACQUIRE) & bit);' '__ATOMIC_ACQUIRE) != 0);'
mutant $S 'int32_t wuji_idle = 54;' 'int32_t wuji_idle = 22;'
