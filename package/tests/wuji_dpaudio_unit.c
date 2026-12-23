/* WujiDpAudio.c for wuji_dpaudio_host.cpp: a boot of its own for each scenario, and each answer that takes a command off its way told to the played DSP. */
#define wuji_dpaudio_turn real_wuji_dpaudio_turn
#define wuji_dpaudio_answer real_wuji_dpaudio_answer
#include "WujiDpAudio.c"
#undef wuji_dpaudio_answer
void dp_unit_reset(void);
void dp_unit_answered(void);
bool wuji_dpaudio_answer(const WarAnswer *a);
void dp_unit_reset(void) {memset(&d, 0, sizeof(d));}
bool wuji_dpaudio_answer(const WarAnswer *a) {
	const bool was = d.answered, ours = real_wuji_dpaudio_answer(a);
	if (!was && d.answered) dp_unit_answered();
	return ours;
}
