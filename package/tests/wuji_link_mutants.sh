# For wuji_link_host.sh MUTATE=1: one defect each in WujiDsiLink.c, all to be caught. mutant <old> <new>
# The tables: a write that is missing, in another place, or another value; the ones that are written twice.
mutant '{0x670, 0x84, 0x84}, ' ''
mutant '{0x590, 0x29, 0x29}, {0x590 | L, 0x2f, 0x2f}' '{0x590 | L, 0x2f, 0x2f}, {0x590, 0x29, 0x29}'
mutant '{0x594, 0x2a, 0x2a}, ' ''
mutant '{0x748, 0x40, 0x40}, ' ''
mutant '{0x748 | L, 0x20, 0x20}' '{0x748 | L, 0x40, 0x40}'
mutant '{0x5e4 | L, 0x9d, 0x8}' '{0x5e4 | L, 0x9d, 0x9}'
mutant '{0x5e0 | L, 0x26, 0x1e}' '{0x5e0 | L, 0x27, 0x1e}'
mutant '{0x528 | L, 0x0, 0xc0}' '{0x528 | L, 0x0, 0x0}'
mutant '{0x20 | L, 0x57, 0x56}, {0x110 | L, 0x19, 0x19}' '{0x110 | L, 0x19, 0x19}, {0x20 | L, 0x57, 0x56}'
mutant '#define PLL_STATIC 130u' '#define PLL_STATIC 131u'
# The steps around them.
mutant '	phy_wr(0x14, phy_rd(0x14) & ~0x20u);
' ''
mutant '	phy_wr(0x3c, 0);
	phy_wr(0x1c, 0);' '	phy_wr(0x1c, 0);
	phy_wr(0x3c, 0);'
mutant '	phy_wr(0x528, 0);
	phy_wr(0x24' '	phy_wr(0x24'
mutant '	phy_wr(0x24, phy_rd(0x24) & ~0x20u);
	delay(1);' '	phy_wr(0x24, phy_rd(0x24) & ~0x20u);'
mutant 'if (!(phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u) || !lanes_still()) {' 'if (!(phy_rd(0x1ac) & 1u) || !lanes_still()) {'
mutant 'if (!(phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u) || !lanes_still()) {' 'if ((phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u) || !lanes_still()) {'
mutant 'if (!(phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u) || !lanes_still()) {' 'if (!(phy_rd(0x140) & 1u) || !lanes_still()) {'
mutant 'if (!(phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u) || !lanes_still()) {' 'if (!(phy_rd(0x140) & 1u) || !(phy_rd(0x1ac) & 1u)) {'
mutant '	phy_wr(0x128, 1);
' ''
mutant '	phy_wr(0x28, 0x80);
	phy_wr(0x28, 0);
' ''
mutant '	phy_wr(0x528, 0xc0);
	delay(1);' '	phy_wr(0x528, 0xc0);'
mutant '	phy_wr(0x528, 0xc0);
	delay(1);' '	delay(1);'
mutant '	phy_wr(0x654, 0);
' ''
mutant '(phy_rd(0x10) & ~0xfu) | 1u' 'phy_rd(0x10)'
mutant '	phy_wr(0x14, phy_rd(0x14) & ~3u);
' ''
mutant '(phy_rd(0x10) & ~0xf0u) | 0x50u' '(phy_rd(0x10) & ~0xf0u) | 0x40u'
mutant 'if (phy_rd(0x10) != 0x51u) {' 'if (false) {'
mutant '++tries > 51u' '++tries > 1u'
mutant '++tries > 51u' '++tries > 5100u'
mutant '	while (!(phy_rd(PLL_LOCK) & 1u)) {' '	while (false) {'
mutant '	phy_wr(0x30, 4);
' ''
mutant 'phy_rd(0x14) | 0x30u' 'phy_rd(0x14) | 0x20u'
mutant '	phy_wr(0x1c, 0);
	phy_wr(0x1c, 1);' '	phy_wr(0x1c, 1);'
mutant '	if (fast) {
		phy_wr(0x14' '	{
		phy_wr(0x14'
mutant '		phy_wr(0x14, phy_rd(0x14) & ~0x10u);' ''
# The clocks: what is on its way is waited for, a root that is off is forced on and let go, and nothing is left to the hardware meanwhile.
mutant 'return gates_to(0) && branch(INTF_BRANCH, false)' 'return branch(INTF_BRANCH, false)'
mutant '(is & ~GATE_BITS) | bits' 'bits'
mutant 'return (cc_rd(LINK_GATE) & GATE_BITS) == bits;' 'return true;'
mutant 'if ((is & GATE_BITS) != bits) {' 'if (true) {'
mutant 'branch(INTF_BRANCH, false) && branch(PIXEL_BRANCH, false) && branch(BYTE_BRANCH, false)' 'branch(BYTE_BRANCH, false) && branch(PIXEL_BRANCH, false) && branch(INTF_BRANCH, false)'
mutant 'branch(PIXEL_BRANCH, false) && ' ''
mutant 'root_to(&link_roots[0], false) && root_to(&link_roots[1], false)' 'root_to(&link_roots[0], false)'
mutant '!root_to(&link_roots[0], true) || !root_to(&link_roots[1], true) || !branch(BYTE_BRANCH, true)' '!branch(BYTE_BRANCH, true) || !root_to(&link_roots[0], true) || !root_to(&link_roots[1], true)'
mutant ' || !branch(INTF_BRANCH, true)' ''
mutant 'return cc_is(at, 1u << 31 | 1u, want);' 'return true;'
mutant '(cc_rd(at) & ~1u) | on' 'on'
mutant '	if (!cc_is(r->cmd, 1u, 0)) {
		return false;
	}
' ''
mutant '		if (cc_rd(r->cmd) >> 31) {' '		if (false) {'
mutant '		if (cc_rd(r->cmd) >> 31) {' '		if (true) {'
mutant 'took = cc_is(r->cmd, 1u << 31, 0);' 'took = true;'
mutant 'cc_wr(r->cmd, cc_rd(r->cmd) | 1u);' 'cc_wr(r->cmd, 1u);'
mutant 'took = cc_is(r->cmd, 1u, 0) &&' 'took ='
mutant ' && !(cc_rd(r->cmd) & r->pending);' ';'
mutant 'if (cc_rd(r->cmd + 4u) != want || (cc_rd(r->cmd) & r->pending)) {' 'if (cc_rd(r->cmd + 4u) != want) {'
mutant '	if ((cc_rd(r->cmd) & 3u) == 2u) {' '	if (cc_rd(r->cmd) & 2u) {'
mutant '		cc_wr(r->cmd, cc_rd(r->cmd) & ~2u);' ''
mutant 'if (us == 20000u) {' 'if (us == 10000u) {'
mutant 'if (us == 20000u) {' 'if (us == 200000u) {'
# What is there is looked at whole, before and after.
mutant '!link_is(link_phy_rows, COUNT(link_phy_rows), fast, false) || ' ''
mutant '!link_is(link_pll_rows, COUNT(link_pll_rows), fast, false) || ' ''
mutant ' || !link_is(link_rest, COUNT(link_rest), fast, true)' ''
mutant 'bool good = (phy_rd(PLL_LOCK) & 1u) && ' 'bool good = '
mutant '(phy_rd(PLL_LOCK) & 1u) && (phy_rd(0x140) & 1u) && (phy_rd(0x1ac) & 1u)' '(phy_rd(PLL_LOCK) & 1u) && (phy_rd(0x1ac) & 1u)'
mutant '(phy_rd(PLL_LOCK) & 1u) && (phy_rd(0x140) & 1u) && (phy_rd(0x1ac) & 1u)' '(phy_rd(PLL_LOCK) & 1u) && (phy_rd(0x140) & 1u)'
mutant '!(cc_rd(r->cmd) & (1u << 31 | r->pending | 3u))' '!(cc_rd(r->cmd) & (1u << 31 | r->pending | 1u))'
mutant '!(cc_rd(r->cmd) & (1u << 31 | r->pending | 3u))' '!(cc_rd(r->cmd) & (1u << 31 | 3u))'
mutant ' && cc_rd(r->cmd + 4u) == r->pll;' ';'
mutant 'good = good && (cc_rd(BYTE_BRANCH) & (1u << 31 | 1u)) == 1u && ' 'good = good && '
mutant ' && (cc_rd(PIXEL_BRANCH) & (1u << 31 | 1u)) == 1u;' ';'
mutant 'good = good && cc_rd(link_ratio[i][0]) == link_ratio[i][1];' ';'
# Quiet, and errors.
mutant 'wuji_backlight_dsi0_read(0x8) & 7u; us' 'wuji_backlight_dsi0_read(0x8) & 4u; us'
mutant 'if (us >= 20000u) {' 'if (us >= 2000000u) {'
mutant 'return (phy_rd(0x14c) & lanes) == lanes;' 'return (phy_rd(0x14c) & lanes) != 0;'
mutant 'is & ~seen[i]' 'is'
mutant 'seen[i] = first ? is : seen[i];' 'seen[i] = is;'
mutant '{0xb4, 0x11111u}' '{0xb4, 0x11u}'
# Back, once, and only to where it was.
mutant 'if (from == mbps || (!from && !undo)) {' 'if (!from && !undo) {'
mutant 'if (from == mbps || (!from && !undo)) {' 'if (from == mbps) {'
mutant 'undo = !from && before == mbps' 'undo = !from && (before == mbps || true)'
mutant 'undo = !from && before == mbps' 'undo = !from && before == mbps && false'
mutant '		gates = cc_rd(LINK_GATE) & GATE_BITS;' ''
mutant 'good = wuji_link_rate() == mbps;' 'good = true;'
mutant '	if (undo) {
		return EFAULT;
	}
' ''
mutant '(!stopped || (clocks_off() && pll_to(!fast)))' '((void)stopped, clocks_off() && pll_to(!fast))'
mutant '(!stopped || (clocks_off() && pll_to(!fast)))' '((void)stopped, pll_to(!fast))'
mutant '(!stopped || (clocks_off() && pll_to(!fast)))' '((void)stopped, true)'
mutant 'clocks_on(gates, !fast) && wuji_link_rate() == from' 'clocks_on(gates, !fast)'
mutant 'clocks_on(gates, !fast) && wuji_link_rate() == from' 'clocks_on(0, !fast) && wuji_link_rate() == from'
mutant 'clocks_on(gates, !fast) && wuji_link_rate() == from' 'clocks_on(gates, fast) && wuji_link_rate() == from'
mutant 'return good ? EIO : EFAULT;' 'return EIO;'
mutant '		IOSleep(1200);' ''
