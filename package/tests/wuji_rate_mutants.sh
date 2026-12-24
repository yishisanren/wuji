# For wuji_rate_host.sh MUTATE=1: one defect each, all to be caught. mutant <file> <old> <new>
D=WujiDpu.c S=WujiDisplayStandby.cpp P0=WujiDpuPresent.cpp B0=BootDiagExport.c L=WujiBacklight.cpp
# Nothing is on its way when the panel is switched.
mutant $D 'return __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST) && wuji_dpu_still();' 'return true;'
mutant $S 'if (!st->held && !st->shut) (void)wuji_dpu_refresh(true);' 'if (!st->held) (void)wuji_dpu_refresh(true);'
mutant $S 'if (!st->held && !st->shut) (void)wuji_dpu_refresh(true);' 'const bool go = !st->held && !st->shut; IOLockUnlock(st->lock); if (go) (void)wuji_dpu_refresh(true); IOLockLock(st->lock);'
mutant $S '    if (!wuji_dpu_rate_stop()) why = kWhyMoving;' '    if (!wuji_dpu_rate_stop()) {}
    if (false) {}'
mutant $S '    st->shut = false;' ''
mutant $S '    if (!st->held) (void)wuji_dpu_refresh(true);
    IOLockUnlock' '    IOLockUnlock'
# 120 Hz first, and the boot's survey before it.
mutant $S '__ATOMIC_ACQUIRE) == 1u) {*run = true; return kSurveyMs;}' '__ATOMIC_ACQUIRE) == 1u) return kSurveyMs;'
mutant $S '__ATOMIC_ACQUIRE) == 1u) {*run = true; return kSurveyMs;}' '__ATOMIC_ACQUIRE) == 1u) {*run = true; if (r.id == r.doing) return kSurveyMs;}'
mutant $P0 '    SURVEY(2u);' ''
mutant $P0 '    SURVEY(1u);' ''
mutant $D ' &&
	    ((ar & AUTOREFRESH_EN) ? ar : __atomic_load_n(&dpu_kept, __ATOMIC_SEQ_CST)) == AUTOREFRESH_EACH' ''
mutant $D '	__atomic_store_n(&dpu_kept, AUTOREFRESH_EACH, __ATOMIC_SEQ_CST);' ''
mutant $S '        if (why) {
            r.good = 0;' '        if (false) {
            r.good = 0;'
mutant $S '            if (r.ours) rateWorse(st, why);' '            if (false) rateWorse(st, why);'
mutant $S '            if (r.ours) rateWorse(st, why);' '            if (true) rateWorse(st, why);'
mutant $S 'if (wuji_dpu_rate_is(kRates[0].count)) return 0;' 'return 0;'
mutant $S '        if (wuji_dpout_busy()) {rateEnd(r, kWhyBusy); return 0;}' ''
mutant $D 'return dpu_va && !sc.ready &&' 'return dpu_va &&'
# What ends a trial.
mutant $S '} else if (!lit || r.id != r.doing || over) {' '} else if (r.id != r.doing || over) {'
mutant $S '} else if (!lit || r.id != r.doing || over) {' '} else if (!lit || over) {'
mutant $S '} else if (!lit || r.id != r.doing || over) {' '} else if (!lit || r.id != r.doing) {'
mutant $S '        else if (r.step == kRateFirst) r.step = kRateLong;' '        else if (r.step == kRateFirst) {r.step = kRateLong; r.until = deadlineIn(kTrialMs);}'
mutant $S 'else if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {' 'else {'
mutant $S 'else if (r.want != hz || (r.step == kRateIdle && r.id == r.doing)) {' 'else if (r.want != hz) {'
mutant $S '            if (soon < wait) wait = soon;' ''
mutant $S '                if (st->rate.id != id) continue;' ''
mutant $S '    if (r.id == r.doing) r.want = kRates[0].hz;' ''
mutant $S '    if (r.id == r.doing) r.want = kRates[0].hz;' '    r.want = kRates[0].hz;'
mutant $S '        thread_wakeup(reinterpret_cast<event_t>(&st->workEvent));
    }
    IOLockUnlock(st->lock);
    return err;' '    }
    IOLockUnlock(st->lock);
    return err;'
mutant $S '        if (!lit || r.id != r.doing) {rateEnd(r, lit ? kWhyNone : kWhyDark); return 0;}
        *run' '        if (r.id != r.doing) {rateEnd(r, lit ? kWhyNone : kWhyDark); return 0;}
        *run'
# The commands, the count, the number.
mutant $S '{144, 2, 50, 0x05}' '{144, 2, 50, 0x06}'
mutant $S '{165, 4, 44, 0x00}' '{165, 4, 50, 0x00}'
mutant $S ' || !dcsShort(st, 0x38, true)' ''
mutant $S '!dcsLong2(st, 0x2f, row.timing, true)' '!dcsLong2(st, 0x2f, row.timing, false)'
mutant $S '!dcsLong2(st, 0x2f, row.timing, true)) why = kWhyCommand;' '!dcsLong2(st, 0x2f, row.timing, true)) why = kWhyNone;'
mutant $S 'if (!why && !wuji_dpu_rate_set(row.count)) why = kWhyCount;' 'if (!why) (void)wuji_dpu_rate_set(row.count);'
mutant $S 'if (!why && !wuji_dpu_rate_set(row.count)) why = kWhyCount;' ''
mutant $D 'return dpu_rd(i + INTF_TEAR_SYNC) == sync;' 'return true;'
mutant $S 'off > want / 100u * 3u + NSEC_PER_SEC' 'off > want / 100u * 30u + NSEC_PER_SEC'
mutant $S 'off > want / 100u * 3u + NSEC_PER_SEC' 'off > want / 100u * 3u'
mutant $S '!wuji_dpu_rate_is(rateRow(hz)->count) ? kWhyCount : kWhyNone' 'kWhyNone'
mutant $S '        wuji_backlight_panel_resume();' '        (void)wuji_backlight_panel_wake();'
mutant $S '    else if (!wuji_backlight_panel_sleep()) why = kWhyCommand;' ''
mutant $L 'kickLevel(level)) native_backlight_stats[2] = (int32_t)level;' 'kickLevel(level)) {}'
mutant $L '    if (((kept & kGateKept) || level) && kickLevel' '    if ((kept & kGateKept) && kickLevel'
mutant $L '    if ((kept & kGateKept) && (kept & kMaxLevel)) native_backlight_stats[2] = (int32_t)(kept & kMaxLevel);' ''
mutant $L '(uint32_t)native_backlight_stats[2] & kMaxLevel;
    if' '(uint32_t)native_backlight_stats[2] & kMaxLevel; gGate = 0; IOLockUnlock(gFifo); IOLockLock(gFifo);
    if'
# Back to 120 Hz, in three steps.
mutant $S '    const uint32_t err = rateSend(st, kRates[0].hz);' '    const uint32_t err = 0;'
mutant $S '        if (why) {rateWorse(st, why); return 0;}' ''
mutant $S '        if (why && r.set == base) {r.good = 0; rateEnd(r, why);}' '        if (why) {r.good = 0; rateEnd(r, why);}'
mutant $S '        if (!lit) {r.t0 = 0; return kIdleMs;}' '        if (!lit) return kIdleMs;'
mutant $S '    if (r.cycled) {rateFault(r); return;}' ''
mutant $S '    if (r.cycled) {rateFault(r); return;}' '    if (true) {rateFault(r); return;}'
mutant $S 'const bool wantOff = st->wantOff || st->cycle;' 'const bool wantOff = st->wantOff;'
mutant $S '            st->cycle = false;          //' '            //'
mutant $S '(st->cycle && over)' 'false'
mutant $S '        r.step = kRateBack;
        if ((why = rateSend(st, base))) rateWorse(st, why);' '        r.step = kRateBack;'
mutant $S '    r.step = kRateFault;
    r.good = 0;' '    r.step = kRateFault;
    r.good = kRates[0].hz;'
mutant $S 'if (r.step == kRateFault || st->state' 'if (st->state'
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
