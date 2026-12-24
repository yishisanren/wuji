# For wuji_dpaudio_host.sh MUTATE=1: one defect each, all to be caught. mutant <file> <old> <new>
D=WujiDpAudio.c A=WujiAudio.cpp
# The clock and what the DSP holds.
mutant $D 'released = !d.permit && d.seen == d.epoch' 'released = !d.permit'
mutant $D 'd.permit && (d.test ? !d.test_over' '(d.test ? !d.test_over'
mutant $D '	if (at_rest()) {
		if (!d.permit) {' '	if (at_rest() || d.gone) {
		if (!d.permit) {'
mutant $D '{"port open", WAR_OP_GRAPH_OPEN, BeOpen, BeOpen, 0}' '{"port open", WAR_OP_GRAPH_OPEN, 0, BeOpen, 0}'
mutant $D '{"stream open", WAR_OP_GRAPH_OPEN, FeOpen, FeOpen, 0}' '{"stream open", WAR_OP_GRAPH_OPEN, 0, FeOpen, 0}'
mutant $D '{"port open", WAR_OP_GRAPH_OPEN, BeOpen, BeOpen, 0}' '{"port open", WAR_OP_GRAPH_OPEN, BeOpen, 0, 0}'
mutant $D '{"port start", WAR_OP_GRAPH_START, BeRuns, 0, 0}' '{"port start", WAR_OP_GRAPH_START, 0, 0, 0}'
mutant $D '{"stream start", WAR_OP_GRAPH_START, FeRuns, 0, 0}' '{"stream start", WAR_OP_GRAPH_START, 0, 0, 0}'
mutant $D '(d.status ? steps[step].refused : steps[step].done)' '(steps[step].done | steps[step].refused)'
mutant $D '			d.slow = true;' '			d.slow = true; d.sent = false;'
mutant $D '			d.slow = true;' '			d.slow = true; d.sent = false; d.held = 0; d.step = Again;'
mutant $D '			if (!d.held) {
				d.tries' '			if (d.held || !d.held) {
				d.tries'
mutant $D '				d.again = now + (1000u << MIN(d.tries, TOLD));' '				d.again = now + 1000u;'
mutant $D '			if (now < d.again) {
				return;
			}' ''
mutant $D 'waiting >= LOST_MS || d.tries >= 3 ||' 'd.tries >= 3 ||'
mutant $D 'waiting >= LOST_MS || d.tries >= 3 ||' 'waiting >= LOST_MS ||'
mutant $D '		if (sent < 0 && d.step < Run) {' '		if (sent < 0) {'
mutant $D '		if (sent < 0 && d.step < Run) {' '		if (false) {'
mutant $D '		if (d.step <= Run && d.step != Idle && !go) {' '		if (false) {'
mutant $D '	if (!d.gone) {
		turn' '	{
		turn'
mutant $D '	if (gone && !d.gone) {' '	if (false) {'
# Whose answer it is.
mutant $D 'ours = d.sent && !d.answered && a->token == d.token &&' 'ours = d.sent && !d.answered &&'
mutant $D '(d.out & 1u << slot) && a->token == d.slot_token[slot];' '(d.out & 1u << slot);'
mutant $D '(d.out & 1u << slot) && a->token == d.slot_token[slot];' 'true;'
mutant $D 'd.playing && a->src_port == WAR_IID_DP_SHMEM && ' 'd.playing && '
mutant $D ' && a->handle == d.link.handle' ''
mutant $D '		    a->address == d.link.dsp + OFFSET + at && ' '		    '
mutant $D '	if (a->dst_port != PORT) {' '	if (a->dst_port != PORT || !d.attached || !d.permit) {'
mutant $D '		const uint32_t token = ++d.serial;
		const int sent = wuji_audio_try_send(b, build' '		const uint32_t token = d.step;
		const int sent = wuji_audio_try_send(b, build'
mutant $D '		const uint32_t token = ++d.serial;
		const int sent = wuji_audio_try_send(b, wuji_ar_dp' '		const uint32_t token = d.slot;
		const int sent = wuji_audio_try_send(b, wuji_ar_dp'
# Beside the speaker.
mutant $D '		if (d.step < Run && quiet) {
			return;
		}' ''
mutant $A 'wuji_dpaudio_turn(g->warm || g->commanding, ' 'wuji_dpaudio_turn(false, '
mutant $A 'if (g->serving && !g->sending) wuji_dpaudio_turn' 'if (g->serving) wuji_dpaudio_turn'
mutant $A 'g->commanding, (g->slave & kFatal) || g->glink.broken);
#endif' 'g->commanding, false);
#endif'
mutant $A '    if (wuji_dpaudio_answer(&a)) return;         // by its port' ''
mutant $A 'wuji_dpaudio_idle() && (g->quiesced' '(g->quiesced'
mutant $A ' || !wuji_dpaudio_idle() ||' ' ||'
mutant $D 'busy ? MIN(ms, 10u) : ms' 'ms'
# The blocks.
mutant $D 'if (now - d.back_at >= STALL_MS) {' 'if (false) {'
mutant $D '		if (ours && a->status) {
			d.bad++;
			give_up("a block comes back with an error", a->status);
		}' ''
mutant $D '			give_up("a block is refused", a->status);' ''
mutant $D '		if (d.out & 1u << slot) {
			break;
		}' ''
mutant $D '	if (d.ring) {
		bzero(d.ring, RING * 4);
	}' ''
mutant $D '		*from = 0;' ''
mutant $D '	} else if (off > DRIFT || off < -DRIFT) {' '	} else if (false) {'
mutant $D '			*frame(at + i) = 0; ' '			;'
mutant $D '#define BLOCKS      8u' '#define BLOCKS      4u'
mutant $D '#define KEEP_MS     5000u' '#define KEEP_MS     0u'
mutant $D '(d.step == Idle || bits == d.bits)' 'true'
mutant $D '		d.page->late = d.page->late + 1;' ''
# The device, and who may play.
mutant $D '	d.want = d.faking = false;' '	d.faking = false;'
mutant $D '} else if (d.plug && d.page->start == d.plug) {' '} else if (d.plug) {'
mutant $D '	d.plug = is ? ++d.plugs : 0;' '	d.plug = is ? 1 : 0;'
mutant $D '	__atomic_store_n(&d.page->seq, d.page->seq + 1, __ATOMIC_RELAXED);' ''
mutant $D '		d.gave_up = true;
		show();
	}' '	}'
mutant $D '		d.gave_up = false;
		d.uid = uid;' '		d.uid = uid;'
mutant $D "name[n] < 0x20 || name[n] > 0x7e ? ' ' : name[n]" 'name[n]'
mutant $D 'd.uid != uid || ' ''
mutant $D 'const bool asked = d.attached && d.monitor && d.sound &&' 'const bool asked = d.attached && d.monitor &&'
mutant $D '	} else if (!d.monitor || !d.sound) {' '	} else if (!d.monitor) {'
mutant $D '	} else if (d.test || d.want || d.fake || !at_rest() || d.gone) {' '	} else if (d.test) {'
mutant $D '	if (!kauth_cred_issuser(kauth_cred_get())) {' '	if (false) {'
mutant $D 'return right ? v << 16 : v;' 'return right ? v : v << 16;'
mutant $D '	if (now >= d.fake) {' '	if (false) {'
mutant $D '		d.fake = 0;
		show();
		d.monitor = true;' '		d.monitor = true;'
# T230: the dead DSP's device, the ring's gate, whose close it is, the lines about what is stale, a channel that is down.
mutant $D ' || !d.attached || d.gone ? NoDevice' ' || !d.attached ? NoDevice'
mutant $D '		d.gone = true;
		d.fake = 0;' '		d.gone = true;'
mutant $D '		show();                      /* no device any more in this boot */' ''
mutant $D '!at_rest() || d.gone) {
			error = EBUSY;
		} else {
			d.fake' '!at_rest()) {
			error = EBUSY;
		} else {
			d.fake'
mutant $D '(d.playing && !d.test) || d.faking ?' 'd.playing || d.faking ?'
mutant $D '(d.playing && !d.test) || d.faking ?' '(d.playing && !d.test) ?'
mutant $D '(d.playing && !d.test) || d.faking ?' 'true ?'
mutant $D '(d.playing && !d.test) || d.faking ?' '(d.step >= StartFe && d.step <= Run && !d.test) || d.faking ?'
mutant $D '			d.page->ring = ShengAudioRingShut;' ''
mutant $D '(a->result_opcode != WAR_OP_GRAPH_CLOSE || a->src_port == d.from)' 'true'
mutant $D '(a->result_opcode != WAR_OP_GRAPH_CLOSE || a->src_port == d.from)' '(a->result_opcode != WAR_OP_GRAPH_CLOSE || a->src_port == WAR_APM_IID)'
mutant $D '			d.from = d.step == OpenBe ? a->src_port : d.from;' ''
mutant $D '	if (d.stray >= TOLD) {
		return;
	}' ''
mutant $D '(d.playing || (a->opcode != WAR_OP_WRITE_DONE' '(true || (a->opcode != WAR_OP_WRITE_DONE'
mutant $D '(d.playing || (a->opcode != WAR_OP_WRITE_DONE' '((a->opcode != WAR_OP_WRITE_DONE'
mutant $D '		d.cut = sent < 0;' ''
mutant $D '((d.gone || d.cut) && !at_rest())' '(d.gone && !at_rest()) || d.cut'
