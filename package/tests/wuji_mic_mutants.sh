# The deliberate defects of wuji_mic_host.sh: file, text, what it becomes.
M=WujiMic.c; A=WujiAudio.cpp; R=WujiAudioReach.c
# votes, clocks, order down (rulings 1 and 4)
mutant $M 'return native_audio_stats[11] & 0xff ?' 'return 0 ?'
mutant $M 'return native_audio_stats[11] & 0xff00 ?' 'return 1 ?'
mutant $M 'if (m->step > StRun && bit && !(m->held & bit)) {' 'if (0) {'
mutant $M 'default:
		if (m->step < StRun) {' 'default:
		if (0) {'
mutant $M 'm->attempt + 1 < COUNT(kRate)) {' '0) {'
mutant $M '		m->error = m->answered ? EIO : ETIMEDOUT;' '		go(m, m->step + 1);'
mutant $M 'StStopStream, StStopDev, StDrain, StRegsOff, StCloseStream, StCloseDev, StUnclkRxTx, StUnclkVa, StUnclkTx, StUnDcodec, StUnMacro,' 'StStopStream, StStopDev, StDrain, StCloseStream, StCloseDev, StUnclkRxTx, StUnclkVa, StUnclkTx, StRegsOff, StUnDcodec, StUnMacro,'
mutant $M '	if (m->regs) {
		set_dec(m, 0x400, 1u << 4, 1u << 4);
	}' ''
mutant $M 'wr32(r->window, r->offset, r->was);' ''
mutant $M 'if (gone && !m->locked) {' 'if (0) {'
# the audio thread (2) and the answers (3)
mutant $M 'if (sent == 0 && now - m->since < MIC_ANSWER_MS) {' 'if (0) {'
mutant $M '		if (quiet) {
			return;
		}' ''
mutant $M 'm->locked = m->lost >= MIC_LOST;' ''
mutant $M '	if (op == WAR_OP_READ_DONE) {
		captured(m, a);' '	if (op == WAR_OP_READ_DONE) {'
mutant $M 'if (!prm && !(a->token & MIC_TOKEN)) {' 'if (1) {'
mutant $M '&& a->token == m->token && !(prm' '&& !(prm'
mutant $M '&& !(prm && basic && !a->status)) {' ') {'
mutant $M '(m->round & 1) * m->reads' '0'
mutant $M '#define MIC_READS       8u' '#define MIC_READS       4u'
mutant $A 'if (g->mic && wuji_mic_answer(&a)) return;' 'if (0) return;'
mutant $A '        serviceMic();
        (void)waitEvents(step);' '        (void)waitEvents(step);'
mutant $A 'g->warm || g->commanding' '0'
mutant $A 'return g->mic ? wuji_mic_idle_ms(ms) : ms;' 'return ms;'
# the start (5)
mutant $M 'memset(m->link.ring, 0, SHENG_AUDIO_RING_FRAMES * sizeof(int16_t));' ''
mutant $M 'm->pos = wuji_audio_frames();' ''
mutant $M '		m->link.ctl->in_frames = 0;' ''
mutant $M 'if (at % m->bytes || slot >= 2 * m->reads || !(m->out & 1u << slot) ||' 'if (slot >= 2 * m->reads ||'
mutant $M 'count = MIN(a->data_bytes, m->bytes - a->offset) / 2;' 'count = MIC_PERIOD;'
mutant $M '+ slot * m->bytes + a->offset);' '+ slot * m->bytes);'
mutant $M 'if (m->off == MIC_READS) {' 'if (0) {'
mutant $M 'if (m->returned == 0 && gap > count) {' 'if (0) {'
# the registers (6)
mutant $M 'set(m, m->va, 0x80, 2, 2);' 'set(m, m->va, 0x80, 1, 1);'
mutant $M 'set(m, dec, 0x100, 0xf0, ((m->how & PickMic) + 1) << 4);' 'set(m, dec, 0x100, 0xf, (m->how & PickMic) + 1);'
mutant $M 'now - m->regs_at >= MIC_UNMUTE_MS) {' '1) {'
mutant $M 'set_dec(m, 0x404, 0xff, 0);' ''
mutant $M 'now - m->hpf_at >= 2) {' '1) {'
# the switch (7)
mutant $M '|| on != 1) {' ') {}
	if (0) {'
mutant $M '|| (how & ~PickAlways)' ''
mutant $M 'what != TestRecord && ' ''
# the ways to record
mutant $M '(m->step == StStartStream) != last' 'm->step == StStartStream'
mutant $M 'if (!(m->how & PickLast) || m->sent) {' 'if (1) {'
mutant $M 'token, &f, mfc)' 'token, &f, 0)'
mutant $M 'MIC_PORT, token, mfc)' 'MIC_PORT, token, 0)'
mutant $M 'two ? 3 : 1' '1'
mutant $M 'm->how & PickBig ? MIC_BIG_READS : MIC_READS' 'MIC_READS'
mutant $M 'set(m, decimator(m), offset + 0x80, mask, value);' ''
mutant $M 'set(m, dec, 0x42c, 0x3f, 0x0a);' ''
mutant $R '{AR_IID_MIC_DMA, AR_IID_CAP_MFC}, {AR_IID_CAP_MFC, AR_IID_CAP_CNV}' '{AR_IID_MIC_DMA, AR_IID_CAP_CNV}, {AR_IID_CAP_MFC, AR_IID_CAP_CNV}'
mutant $M 'va ? WAR_LPAIF_VA : WAR_LPAIF_RXTX' 'WAR_LPAIF_RXTX'
mutant $M 'if (!req->newptr) {' 'if (0) {'
mutant $M 'm->failed && m->failed_gen == gen' '0'
# a READ of another recording, and what the DSP keeps
mutant $M '((a->token & MIC_TOKEN) && a->token != m->slot_token[slot])' '0'
mutant $M 'm->slot_token[slot] = token;' ''
mutant $M 'm->leak |= status && bit;' ''
mutant $M 'm->leak |= status && bit;' 'm->leak |= status != 0;'
mutant $M 'm->leak |= status && bit;' 'm->leak |= m->answered && status && bit;'
mutant $M 'case StOpenDev: case StCloseDev: return HasDev;' ''
mutant $M 'case StOpenStream: case StCloseStream: return HasStream;' ''
