// Host test of the external display's sound on the audio thread: the real WujiAudio.cpp, WujiDpAudio.c, WujiMic.c and WujiAudioReach.c, on
// wuji_mic_host.cpp's played DSP with the DisplayPort graphs beside it. The test itself is the thread of the display's output and the plug-in. What must
// never happen is asked every millisecond: the link's clock off while the DSP has anything of the port, or a command for it on its way.
//   wuji_dpaudio_host trace <wuji-f>    as wuji_mic_host's: this sound is linked, but off
//   wuji_dpaudio_host                   the microphones' scenarios, then this sound's
//   wuji_dpaudio_host old               this sound's with a plug-in that does not look whether the ring is open
#define DP_AUDIO
#include "wuji_mic_host.cpp"
extern "C" void dp_unit_reset(void);

struct DpDsp {
    bool clock = false;                                          // the link's
    struct Graph {bool open, prepared, started;} port = {}, stream = {};
    std::deque<Packet> writes;
    std::vector<std::string> log;                                // the commands, by name
    std::vector<std::vector<uint8_t>> old;                       // every answer there was
    std::vector<uint32_t> played;                                // the frames, as they came
    std::vector<uint32_t> tokens;
    unsigned pending = 0, portBits = 0, blocks = 0, starved = 0, most = 0;
    uint64_t playedUs = 0, periodUs = 10000;
    // What a scenario changes; the n-th command, counted from 1, 0 none.
    unsigned refuse = 0, lose = 0, slow = 0, slowMs = 0;
    std::string refuseAll;                                       // every command of this name
    bool noBlocks = false, gives = false;                        // gives: a stop gives back the blocks that have not been played
    uint32_t apm = 1;                                            // who answers the graphs' commands
    unsigned wrong = 0;                                          // in the answer to a block: 1 the module, 2 the memory's handle, 3 the address
    uint32_t blockStatus = 0, writeStatus = 0;
    uint64_t noRoomUntil = 0;
    std::function<void(unsigned)> sent;                          // told of each command, by its number
} dp;
static bool dpHolds() {return dp.port.open || dp.stream.open || dp.pending;}
static void dpReply(uint32_t from, uint32_t opcode, uint32_t token, std::initializer_list<uint32_t> words, uint64_t at) {
    std::vector<uint32_t> w = {0, 0, from, 0x2004, token, opcode};
    w.insert(w.end(), words);
    w[0] = 6u << 4 | (uint32_t)(w.size() * 4) << 8;
    const std::vector<uint8_t> b((uint8_t *)w.data(), (uint8_t *)(w.data() + w.size()));
    dp.old.push_back(b);
    auto i = dsp.out.end();
    while (i != dsp.out.begin() && (i - 1)->at > at) --i;
    dsp.out.insert(i, {at, b});
}
static unsigned gSentInTurn, gCommandsInTurn;
static int dpSend(const uint8_t *p, uint32_t n) {
    assert(!gInMic && !gTrace);
    if (gNow < dp.noRoomUntil) return QcomGlinkAgain;
    const uint32_t token = le(p + 16), op = le(p + 20), to = le(p + 12);
    assert(le(p) >> 8 == n && dp.clock && "a packet for a port without its clock");
    for (size_t i = dp.tokens.size() > 40 ? dp.tokens.size() - 40 : 0; i < dp.tokens.size(); ++i) assert(dp.tokens[i] < token);
    dp.tokens.push_back(token);
    ++gSentInTurn;
    if (op == 0x0400100A) {
        const uint32_t from = le(p + 24) - 0xaf000000, slot = (from - 0xc000) / 1920;
        assert(to == 0x60a0 && dp.stream.started && dp.port.started && le(p + 28) == 1 && le(p + 32) == 77 && le(p + 36) == 1920);
        assert(from >= 0xc000 && slot < 8 && (from - 0xc000) % 1920 == 0);
        for (const Packet &w : dp.writes) assert(le(w.bytes.data() + 24) != le(p + 24) && "a buffer the DSP still has");
        if (dp.writeStatus) dpReply(to, 0x02001005, token, {op, dp.writeStatus}, gNow + 2);
        else dp.writes.push_back({gNow, {p, p + n}});
        dp.most = std::max(dp.most, (unsigned)dp.writes.size());
        return QcomGlinkOk;
    }
    ++gCommandsInTurn;
    assert(!dp.pending && "a second command before the answer to the first");
    const uint32_t a = op == 0x01001006 ? le(p + 40) : le(p + 60);
    const char *what = op == 0x01001000 ? "open" : op == 0x01001001 ? "prepare" : op == 0x01001002 ? "start" : op == 0x01001003 ? "stop" :
        op == 0x01001004 ? "close" : (assert(op == 0x01001006), "config");
    char name[32];
    snprintf(name, sizeof name, "%s%x", what, a);
    dp.log.push_back(name);
    const unsigned number = (unsigned)dp.log.size();
    assert(to == (a == 0x60a0 ? 0x60a0u : 1u));
    if (a == 0x60b1) {                                           // rate, width and channels of the hardware port, then its interface: all 0
        for (uint32_t i = 40; i + 16 <= n; i += 4) {
            if (le(p + i) == 0x60b1 && le(p + i + 4) == 0x08001017) {assert(le(p + i + 16) == 48000); dp.portBits = le(p + i + 20) & 0xffff; assert(le(p + i + 20) >> 16 == 2);}
            if (le(p + i) == 0x60b1 && le(p + i + 4) == 0x08001154) assert(le(p + i + 8) == 16 && !le(p + i + 16) && !le(p + i + 20) && !le(p + i + 24));
        }
    }
    ++dp.pending;                                                // from here on the DSP may do it at any time
    const bool refused = dp.refuse == number || dp.refuseAll == name;
    if (!refused && op != 0x01001006) {
        assert(a == 0x400b || a == 0x4010);
        DpDsp::Graph &x = a == 0x4010 ? dp.port : dp.stream;
        switch (op) {
        case 0x01001000: assert(!x.open && (a == 0x4010 || dp.port.open)); x.open = true; break;
        case 0x01001001: assert(x.open); x.prepared = true; break;
        case 0x01001002: assert(x.prepared); x.started = true; dp.playedUs = gNow * 1000; break;
        case 0x01001003:
            for (const Packet &w : dp.writes) if (dp.gives) dpReply(0x60a0, 0x05001004, le(w.bytes.data() + 16), {le(w.bytes.data() + 24), 1, 77, 0}, gNow + 2);
            x.started = x.prepared = false; dp.writes.clear(); break;
        default: assert(x.open); x = {}; dp.writes.clear(); break;
        }
    }
    if (dp.sent) dp.sent(number);
    if (dp.lose == number) return QcomGlinkOk;
    dpReply(to == 1 ? dp.apm : to, 0x02001005, token, {op, refused ? 9u : 0u}, gNow + (dp.slow == number ? dp.slowMs : 2));
    return QcomGlinkOk;
}
static void dpMs() {
    assert((dp.clock || !dpHolds()) && "the link's clock is off and the DSP has the port");
    if (dp.stream.started && dp.port.started && gNow * 1000 >= dp.playedUs + dp.periodUs) {
        dp.playedUs += dp.periodUs;
        if (dp.writes.empty()) {
            dp.starved += dp.blocks != 0;
        } else if (!dp.noBlocks) {
            const Packet w = dp.writes.front();
            dp.writes.pop_front();
            const uint32_t *f = (const uint32_t *)(gBuffer + (le(w.bytes.data() + 24) - 0xaf000000));
            dp.played.insert(dp.played.end(), f, f + 480);
            ++dp.blocks;
            dpReply(dp.wrong == 1 ? 0x6000 : 0x60a0, 0x05001004, le(w.bytes.data() + 16), {le(w.bytes.data() + 24), dp.wrong == 3 ? 2u : 1u, dp.wrong == 2 ? 78u : 77u, dp.blockStatus}, gNow);
        }
    }
    if (!dsp.out.empty() && dsp.out.front().at <= gNow) gWoken = true;
}
extern "C" void dp_unit_answered(void) {if (dp.pending) --dp.pending;}
static void dpBoot() {dp = DpDsp(); dp_unit_reset(); gDpOid = nullptr;}
static ShengAudioDisplay *page;
static uint32_t *pcm;
static bool gOldPlugIn;
extern "C" void real_wuji_dpaudio_turn(bool quiet, bool gone);
extern "C" void wuji_dpaudio_turn(bool quiet, bool gone) {
    gSentInTurn = gCommandsInTurn = 0;
    const uint64_t t = gNow;
    const size_t opens = dp.log.size();
    const uint32_t ring = page ? page->ring : 0;
    real_wuji_dpaudio_turn(quiet, gone);
    if (page) {                                                  // open while the ring is emptied, and from its first period on; what is in it then comes from after that
        assert(page->ring == ShengAudioRingShut || page->ring == ShengAudioRingOpen);
        if (page->ring == ShengAudioRingOpen && !gone) assert(dp.stream.started || (page->plug && !dpHolds() && !strcmp((const char *)page->name, "Display test")));
        if (page->ring != ring && ring == ShengAudioRingShut) for (unsigned i = 0; i < SHENG_AUDIO_RING_FRAMES; ++i) assert(!pcm[i] && "old sound in a ring that opens");
    }
    quiet = g->warm || g->commanding;
    gone = (g->slave & kFatal) || g->glink.broken;
    assert(!g->sending && gNow == t && gCommandsInTurn <= 1 && gSentInTurn - gCommandsInTurn <= 8 && !(gone && gSentInTurn));
    if (quiet && dp.log.size() > opens) assert(!dp.log.back().compare(0, 2, "st") || !dp.log.back().compare(0, 2, "cl"));   // stop or close
    if (quiet && dp.log.size() > opens) assert(dp.log.back().compare(0, 5, "start"));
}

// ---- the plug-in ----
static uint32_t gFrame;                                          // the music: every frame another one, never 0
static uint64_t gWritten;
static void plugIn() {
    page = static_cast<ShengAudioDisplay *>(sheng_audio_memory(ShengAudioMemoryDisplay)->getBytesNoCopy());
    pcm = static_cast<uint32_t *>(sheng_audio_memory(ShengAudioMemoryDisplayRing)->getBytesNoCopy());
    CHECK(page->ring == ShengAudioRingShut && page->magic == SHENG_AUDIO_DISPLAY_MAGIC && page->version == 1 && page->ring_frames == 65536 && page->lead_frames == 14400);
}
static bool gMusic;
static void music() {                                            // each 10 ms: up to the lead ahead of now, added to what is there, as the plug-in does
    if (!gMusic) return;
    const uint64_t to = framesNow() + page->lead_frames;
    if (gOldPlugIn || page->ring != ShengAudioRingShut) {
        for (uint64_t f = std::max(gWritten, framesNow()); f < to; ++f) pcm[f & 65535] += 0x10001 * (++gFrame % 30000 + 1);
        page->written = to;
        page->written_host = mach_absolute_time();
    }
    gWritten = to;                                               // shut: this cycle's sound is nowhere
    gPlan.push_back({gNow + 10, music});
}
static int start() {page->start = page->plug; ++gInAsker; const int r = sheng_audio_request(ShengAudioStartDisplay); --gInAsker; return r;}
static void playOn() {CHECK(!start()); gMusic = true; gWritten = 0; music();}
static void playOff() {gMusic = false; ask(ShengAudioStopDisplay);}

// ---- the display's output, as WujiDp.cpp goes about it ----
static bool gLit, gSounds;
static void light(const char *name = "RV100 Max", uint32_t uid = 0x12345678, bool sound = true) {gLit = true; dp.clock = true; wuji_dpaudio_present(name, uid, sound);}
static void watchRound() {                                       // sound()
    if (!gLit) return;
    if (wuji_dpaudio_asked()) {gSounds = true; wuji_dpaudio_grant();}
    else if (gSounds) {wuji_dpaudio_revoke(); if (wuji_dpaudio_released()) gSounds = false;}
}
static void watchFor(uint64_t ms) {for (uint64_t i = 0; i < ms; i += 100) {watchRound(); serveFor(std::min<uint64_t>(100, ms - i));}}
static bool dark(uint64_t limit = 500) {                         // hush(), then the clocks; false: they stay on
    wuji_dpaudio_revoke();
    for (uint64_t ms = 0; gSounds && !wuji_dpaudio_released(); ms += 5) {if (ms >= limit) return false; serveFor(5);}
    gLit = gSounds = dp.clock = false;
    return true;
}
static bool pull(uint64_t limit = 500) {wuji_dpaudio_absent(); CHECK(!page || !page->plug || wuji_dpaudio_asked() == false); return dark(limit);}

static int sys(const char *value) {
    sysctl_req r = {value, true, strlen(value), nullptr};
    return gDpOid->oid_handler(gDpOid, nullptr, 0, &r);
}
static std::string status() {
    char b[1024] = "";
    sysctl_req r = {nullptr, true, 0, b};
    CHECK(!gDpOid->oid_handler(gDpOid, nullptr, 0, &r));
    CHECK(strlen(b) < 760);
    return b;
}
static bool says(const char *what) {return status().find(what) != std::string::npos;}
static std::string names(size_t from = 0) {std::string s; for (size_t i = from; i < dp.log.size(); ++i) s += dp.log[i] + " "; return s;}
#define DP_UP "open4010 config60b1 prepare4010 start4010 open400b config60a1 config60a0 prepare400b start400b "
#define DP_DOWN "stop400b close400b stop4010 close4010 "
static void beginDp(const char *n, bool on = true) {
    name = n;
    gMusic = false; gFrame = 0; gLit = gSounds = false; page = nullptr; hostRoot = true;
    boot(0x1000004, 1);
    serveFor(6000);
    CHECK(g->serving && gDpOid && dp.log.empty());
    plugIn();
    CHECK(!page->plug);
    if (on) {CHECK(!sys("6")); light(); CHECK(page->plug == 1);}
}
static void beginPlaying(const char *n) {beginDp(n); playOn(); watchFor(1500); CHECK(names() == DP_UP && dp.blocks > 100 && !dp.starved);}
// The music came out as it went in, over the last n frames.
static bool musicGood(size_t n) {
    if (dp.played.size() < n) return false;
    for (size_t i = dp.played.size() - n + 1; i < dp.played.size(); ++i)
        if (!dp.played[i] || dp.played[i] != 0x10001 * ((dp.played[i - 1] & 0xffff) % 30000 + 1)) return false;
    return true;
}
static bool quietBut(std::initializer_list<const char *> lines) {   // nothing else in the log since the last look
    std::string l;
    bool good = true;
    size_t at = 0;
    while (at < gLog.size()) {
        const size_t end = gLog.find('\n', at);
        l = gLog.substr(at, end - at);
        at = end + 1;
        bool known = l.compare(0, 14, "audio: display") != 0;
        for (const char *x : lines) known = known || l.find(x) != std::string::npos;
        if (!known) {printf("said: %s\n", l.c_str()); good = false;}
    }
    return good;
}

static void dpScenarios() {
    beginPlaying("a monitor, music, a stop, music again, and the monitor goes");
    CHECK(musicGood(40000) && dp.portBits == 16 && dp.most == 8 && says("answers=0 0 0 0 0 0 0 0 0 - - - - ") && says("permit=1") && says("late=0 "));
    CHECK(!strcmp((const char *)page->name, "RV100 Max") && page->uid == 0x12345678 && !(page->seq & 1));
    CHECK(wuji_audio_busy() && wuji_dpaudio_idle_ms(250) == 10);
    playOff();
    watchFor(4900);
    CHECK(names() == DP_UP && !dp.starved);                      // 5 s on, silent
    playOn();
    watchFor(1000);
    CHECK(names() == DP_UP && musicGood(20000));
    playOff();
    watchFor(5400);
    CHECK(names() == DP_UP DP_DOWN && !dpHolds() && wuji_dpaudio_idle_ms(250) == 250 && !wuji_audio_busy() && page->plug == 1);
    const size_t sent = dp.tokens.size();
    watchFor(3000);
    CHECK(dp.tokens.size() == sent && !wuji_dpaudio_released());
    playOn();
    watchFor(1000);
    CHECK(names() == DP_UP DP_DOWN DP_UP && musicGood(20000) && says("stale=0 "));
    CHECK(pull(200) && names() == DP_UP DP_DOWN DP_UP DP_DOWN && !page->plug && says("wanted=0") && !wuji_audio_busy());
    CHECK(start() && !dpHolds());                                // no device, no start
    CHECK(quietBut({"device 1", "monitor '", "wuji_dpaudio=6", "closed:"}));

    beginPlaying("the screen goes dark and comes back, again and again: the device and what plays stay, nothing old is heard");
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(page->ring == ShengAudioRingOpen && dark(200) && page->plug == 1 && says("wanted=1") && !dpHolds() && page->ring == ShengAudioRingShut);
        const std::vector<uint32_t> was(pcm, pcm + SHENG_AUDIO_RING_FRAMES);
        serveFor(2000 + i * 333);
        CHECK(page->ring == ShengAudioRingShut && (gOldPlugIn || !memcmp(was.data(), pcm, sizeof(uint32_t) * was.size())));
        const size_t before = dp.played.size();
        light();
        watchFor(1500);
        CHECK(page->plug == 1 && dp.played.size() > before + 40000 && musicGood(40000));
        for (size_t k = before; k < dp.played.size() - 40000; ++k) CHECK(!dp.played[k] || (dp.played[k] & 0xffff) + 60000 > gFrame % 30000);
    }

    // Taken back in the middle of each step: while the command is on its way, and just after its answer; up and down.
    for (unsigned step = 1; step <= 13; ++step) for (unsigned late = 0; late < 2; ++late) for (unsigned gone = 0; gone < 2; ++gone) {
        beginDp("the permission goes in the middle of a step");
        dp.sent = [=](unsigned n) {if (n == step) at(late ? 3 : 0, [=] {if (gone) wuji_dpaudio_absent(); else wuji_dpaudio_revoke();});};
        watchRound();
        playOn();
        if (step > 9) at(500, playOff);
        for (unsigned ms = 0; ms < 7000 && dp.log.size() < step; ms += 5) serveFor(5);
        serveFor(4);
        dp.sent = nullptr;
        CHECK(dp.log.size() >= step && dark(300) && !dpHolds());
        const std::string s = names();
        CHECK(s.find("close4010 ") + 10 == s.size() && (s.find("open400b") == std::string::npos) == (s.find("close400b") == std::string::npos));
        CHECK((s.find("start400b") == std::string::npos) == (s.find("stop400b") == std::string::npos) && !says("error="));
        CHECK((page->plug == 0) == (gone == 1));
        light();
        if (gone || step > 9) playOn();
        watchFor(1000);
        CHECK(page->plug == 1 + gone && musicGood(20000) && !says("resyncs=1"));
    }

    // A slow answer to each command, 1.3 s as seen on the tablet and 7 s, with the monitor pulled meanwhile: nothing follows before it, the clock stays.
    for (unsigned step = 1; step <= 13; ++step) for (unsigned ms : {1300u, 7000u}) {
        beginDp("an answer comes late");
        dp.slow = step; dp.slowMs = ms;
        watchRound();
        playOn();
        at(step > 9 ? 500 : 60 + step * 20, [] {wuji_dpaudio_absent();});
        for (unsigned t = 0; t < 7000 && dp.log.size() < step; t += 5) serveFor(5);
        wuji_dpaudio_revoke();
        const std::string s = names();
        serveFor(ms - 200);
        CHECK(names() == s && !wuji_dpaudio_released() && (page->plug == 0));
        CHECK(says("STUCK") == (ms > 5500) && count("no answer to") == 1);
        CHECK(!start() == false);
        serveFor(500);
        CHECK(wuji_dpaudio_released() && !dpHolds() && !says("STUCK") && dark(5) && count("has come after") == 1);
        light();
        playOn();
        watchFor(1500);
        CHECK(page->plug == 2 && musicGood(30000));
    }

    for (unsigned step = 1; step <= 13; ++step) {
        beginDp("an answer never comes: the clock stays for good, and the speaker and the microphone do not mind");
        dp.lose = step;
        watchRound();
        playOn();
        if (step > 9) at(500, [] {wuji_dpaudio_revoke();});
        for (unsigned t = 0; t < 7000 && dp.log.size() < step; t += 5) serveFor(5);
        CHECK(!dark(20000) && !wuji_dpaudio_released() && dp.log.size() == step && says("STUCK: the display's clock stays on, restart the tablet"));
        const size_t speaker = dsp.starved;
        ask(ShengAudioStartOutput);
        ask(ShengAudioStartInput);
        serveFor(3000);
        CHECK(g->running && dsp.starved == speaker && recording() && ringGood(40000) && !native_audio_serve[5]);
        CHECK(count("no answer to") == 1 && wuji_audio_sleep(6000) == ETIMEDOUT);
        wuji_dpaudio_absent();                                   // and nothing new
        light();
        serveFor(3000);
        CHECK(dp.log.size() == step && !wuji_dpaudio_released());
    }

    for (unsigned step = 1; step <= 9; ++step) {
        beginDp("the DSP refuses a step: everything back, no device until it is asked for again");
        dp.refuse = step;
        watchRound();
        playOn();
        watchFor(600);
        CHECK(!page->plug && !dpHolds() && wuji_dpaudio_released() && !gSounds && says("error=the DSP refuses (0x9)") && count("FAILED") == 1);
        const std::string s = names();
        CHECK((s.find("open4010 close") == std::string::npos) && (step == 1) == (s == "open4010 ") && s.find("close400b") == (step > 5 ? s.size() - 29 : std::string::npos));
        const size_t was = dp.log.size();
        watchFor(5000);
        CHECK(dp.log.size() == was);
        dark(); serveFor(500); light(); watchFor(500);
        CHECK(!page->plug && dp.log.size() == was);              // the same plug: it stays so
        CHECK(!sys("6") && page->plug == 2 && !says("error="));
        playOn();
        watchFor(1500);
        CHECK(musicGood(30000));
    }
    beginDp("refused, and the monitor plugged in anew");
    dp.refuse = 3;
    watchRound(); playOn(); watchFor(600);
    CHECK(!page->plug && pull());
    light();
    CHECK(page->plug == 2);

    beginPlaying("a stop is refused: the closes count");
    dp.refuse = 10;
    CHECK(pull(200) && names() == DP_UP DP_DOWN);
    beginPlaying("a close is refused once: once more a second later");
    dp.refuse = 11;
    CHECK(!pull(900) && dpHolds() && pull(400) && names() == DP_UP DP_DOWN "close400b " && !says("STUCK"));
    beginPlaying("the port's close is refused for good: tried at longer and longer times, and the clock stays");
    dp.refuseAll = "close4010";
    {
        std::vector<uint64_t> tries;
        dp.sent = [&](unsigned) {if (dp.log.back() == "close4010") tries.push_back(gNow);};
        CHECK(!pull(80000) && !wuji_dpaudio_released() && says("STUCK"));
        dp.sent = nullptr;
        CHECK(tries.size() == 9 && count("does not let go") == 4);
        for (unsigned i = 1; i < 9; ++i) CHECK(tries[i] - tries[i - 1] >= (1000u << std::min(i - 1, 4u)) && tries[i] - tries[i - 1] < (1000u << std::min(i - 1, 4u)) + 40);
        dp.refuseAll = "";
        CHECK(pull(17000) && !says("STUCK"));
        light();
        playOn();
        watchFor(1000);
        CHECK(musicGood(20000));
    }

    beginPlaying("answers of before, all of them once more, while it plays, while it closes and after");
    CHECK(pull());
    light();
    playOn();
    watchFor(1000);
    {
        const auto replay = [] {const auto old = dp.old; for (const auto &b : old) dsp.out.push_back({gNow, b}); dp.old.clear();};
        const unsigned before = dp.pending;
        replay();
        watchFor(1000);
        CHECK(musicGood(20000) && before == 0 && !says("stale=0 ") && !dp.starved && dp.most == 8 && page->plug == 2);
        const auto old = dp.old;
        at(4, [=] {for (const auto &b : old) dsp.out.push_back({gNow, b});});
        CHECK(pull(400) && !dpHolds());
        replay();
        serveFor(500);
        CHECK(!dpHolds() && says("state=idle") && !says("error="));
    }

    beginPlaying("an old answer to the same command, before its own");
    CHECK(pull());
    light();
    playOn();
    watchFor(1000);
    dp.slow = 26; dp.slowMs = 800;                               // the last close
    dp.sent = [](unsigned n) {if (n == 26) for (const auto &b : dp.old) dsp.out.push_back({gNow, b});};
    CHECK(!pull(600) && dp.pending == 1 && dp.log.size() == 26 && pull(400) && !dpHolds());
    dp.sent = nullptr;

    for (unsigned wrong = 1; wrong <= 3; ++wrong) {
        beginPlaying("blocks come back from another module, with another handle or address: not ours, so none came back");
        dp.wrong = wrong;
        watchFor(1500);
        CHECK(says("error=no block comes back") && !page->plug && !dpHolds());
    }
    // An answer to a close from somebody else, right in all the rest: the clock waits for the DSP's own.
    for (unsigned step : {11u, 13u}) for (uint32_t from : {0u, 0x60a0u, 2u}) {
        beginPlaying("a close is answered by another module");
        dp.slow = step; dp.slowMs = 800;
        dp.sent = [=](unsigned n) {if (n == step) dpReply(from, 0x02001005, dp.tokens.back(), {0x01001004, 0}, gNow + 1);};
        CHECK(!pull(600) && dp.pending == 1 && dp.log.size() == step && !wuji_dpaudio_released() && says("stale=1 ") && pull(400) && !dpHolds() && names() == DP_UP DP_DOWN);
        char line[200];
        snprintf(line, sizeof line, "stale answer 2001005 (to 1001004) from %x token %x status 0 block ffffffff high", from, dp.tokens[dp.tokens.size() - (step == 11 ? 3 : 1)]);
        CHECK(count(line) == 1 && count("stale answer") == 1 && count(step == 11 ? "waiting at stream close: token" : "waiting at port close: token") == 1 && count("from 1, blocks") == 1);
        dp.sent = nullptr;
    }
    beginDp("the graphs' commands are answered under another number: the open's is the one");
    dp.apm = 0x5001;
    watchRound(); playOn(); watchFor(1500);
    CHECK(names() == DP_UP && musicGood(20000) && pull(200) && names() == DP_UP DP_DOWN && says("stale=0 "));
    beginPlaying("the blocks that are left come back after the stop: counted, and not worth a line");
    dp.gives = true;
    CHECK(pull(200) && !says("stale=0 ") && !count("stale answer"));
    beginPlaying("blocks whose answers do not fit: the first few lines say why, without an address");
    dp.wrong = 3;
    watchFor(1500);
    CHECK(count("stale answer 5001004 (to 0) from 60a0 token") == 4 && count("high 1 handle 4d") == 4 && count("blocks ff handle 4d") == 4 && !count("block af"));

    beginPlaying("blocks do not come back");
    dp.noBlocks = true;
    watchFor(1200);
    CHECK(says("error=no block comes back") && !page->plug && !dpHolds() && !gSounds);
    beginPlaying("a block comes back with an error");
    dp.blockStatus = 5;
    watchFor(300);
    CHECK(says("error=a block comes back with an error (0x5)") && says("bad=") && !page->plug && !dpHolds());
    beginPlaying("a block is refused");
    dp.writeStatus = 6;
    watchFor(300);
    CHECK(says("error=a block is refused (0x6)") && !page->plug && !dpHolds());

    beginDp("the link is full for a while, on the way up, in the music and on the way down");
    dp.noRoomUntil = gNow + 300;
    watchRound();
    playOn();
    watchFor(1500);
    CHECK(musicGood(30000));
    dp.noRoomUntil = gNow + 60;                                  // less than there is on its way
    watchFor(500);
    CHECK(!dp.starved && musicGood(40000));
    dp.noRoomUntil = gNow + 700;
    CHECK(!pull(600) && pull(200));

    beginPlaying("the channel goes and comes back: it is closed then, not before");
    g->channel->up = 0;
    CHECK(!says("STUCK") && !dark(50) && says("STUCK") && !dark(5000) && dpHolds() && !wuji_dpaudio_released() && says("STUCK") && says("waiting_ms=0"));
    g->channel->up = 1;
    CHECK(dark(200) && !dpHolds() && !says("STUCK"));
    beginDp("no channel at the start");
    g->channel->up = 0;
    watchRound(); playOn(); watchFor(300);
    CHECK(says("error=the channel is down") && wuji_dpaudio_released() && !page->plug && !says("STUCK"));

    beginPlaying("the DSP dies: nothing is sent any more, the clock stays");
    g->slave |= kFatal;
    {
        const size_t n = dp.tokens.size();
        CHECK(!pull(9000) && dp.tokens.size() == n && says("state=the DSP is gone") && says("STUCK") && !page->plug && !wuji_dpaudio_asked());
        CHECK(sys("3") != 0 && dp.tokens.size() == n);
    }
    for (unsigned how = 0; how < 4; ++how) {                     // with a device, a tone, the display that is none, or nothing at that moment
        beginDp("the DSP is dead: no device any more, whatever is asked for", how < 2);
        if (how == 0) {watchRound(); playOn(); watchFor(500);}
        if (how == 1) at(300, [] {g->slave |= kFatal;}); else if (how == 2) CHECK(!sys("2") && page->plug);
        if (how == 1) {for (unsigned i = 0; i < 9; ++i) at(i * 100, watchRound); CHECK(page->plug && sys("3"));}
        g->slave |= kFatal;
        serveFor(300);
        CHECK(!page->plug && says("state=the DSP is gone") && !wuji_dpaudio_asked() && wuji_dpaudio_idle() == (how > 1));
        const size_t n = dp.tokens.size();
        for (const char *v : {"6", "7"}) CHECK(!sys(v) && !page->plug);
        light("Next", 0x99);
        serveFor(500);
        CHECK(sys("2") == EBUSY && sys("3") == EBUSY && start() && !page->plug && !wuji_dpaudio_asked() && dp.tokens.size() == n && page->ring == (how == 0 ? ShengAudioRingOpen : ShengAudioRingShut));
    }
    beginDp("the DSP dies while nothing plays: the clock may go");
    watchFor(300);
    g->slave |= kFatal;
    watchFor(800);
    CHECK(!page->plug && !gSounds && pull(50) && !says("STUCK"));

    for (int ppm : {-400, 400}) {
        beginPlaying("the DSP's clock is the link's, not ours");
        dp.periodUs = 10000 - ppm * 10000 / 1000000;
        dp.playedUs = gNow * 1000;
        // 400 ppm are 4 us a period: 30 ms in 75 s
        const unsigned was = (unsigned)dp.starved;
        watchFor(170000);
        CHECK(dp.starved == was && (says("resyncs=2 ") || says("resyncs=1 ")) && says("late=0 "));
        size_t jumps = 0, silent = 0;
        for (size_t i = 40000; i < dp.played.size(); ++i) {
            silent += !dp.played[i];
            jumps += dp.played[i] && dp.played[i - 1] && dp.played[i] != 0x10001 * ((dp.played[i - 1] & 0xffff) % 30000 + 1);
        }
        CHECK(jumps <= 2 && silent <= 2 * 4 * 480);
    }

    beginPlaying("the speaker and the microphone beside it, starting and stopping: not one gap in any of the three");
    ask(ShengAudioStartInput);
    watchFor(700);
    for (unsigned i = 0; i < 3; ++i) {
        ask(ShengAudioStartOutput);
        watchFor(2000 + i * 77);
        ask(ShengAudioStopOutput);
        watchFor(5600);
        CHECK(!g->running && !dsp.starved && !dp.starved && musicGood(300000) && ringGood(48000));
    }
    CHECK(!native_audio_serve[5] && !g->dropped && says("resyncs=0 ") && says("late=0 "));
    beginDp("it starts while the speaker does");
    watchRound();
    ask(ShengAudioStartOutput);
    at(20, playOn);
    watchFor(2500);
    CHECK(g->running && !dsp.starved && musicGood(40000) && names() == DP_UP);

    for (unsigned ms = 1; ms <= 40; ms += 3) {
        beginDp("the speaker starts while it opens: it waits");
        watchRound();
        playOn();
        at(ms, [] {ask(ShengAudioStartOutput);});
        watchFor(2500);
        CHECK(g->running && !dsp.starved && musicGood(40000) && names() == DP_UP);
    }
    for (unsigned i = 0; i < 10; ++i) {
        gSpeakerWaits = gNow + 20;                               // in the middle of one of the speaker's sends nothing else is sent
        watchFor(50);
    }
    CHECK(!native_audio_serve[5] && musicGood(40000));

    beginDp("the audio server falls behind: late periods are counted and silent");
    watchRound(); playOn(); watchFor(1000);
    gMusic = false;
    watchFor(400);
    page->written_host = mach_absolute_time();                   // it writes, but for a time that is over
    watchFor(100);
    CHECK(!says("late=0 ") && page->late && !dp.played.back());

    // ---- what macOS is told ----
    beginDp("which monitor: another one, the same one, one without sound, a name of junk");
    CHECK(page->plug == 1);
    light();
    CHECK(page->plug == 1);
    light("RV100 Max", 0x12345679);
    CHECK(page->plug == 2 && page->uid == 0x12345679);
    light("Other");
    CHECK(page->plug == 3 && !strcmp((const char *)page->name, "Other"));
    light("Mute", 7, false);
    CHECK(!page->plug && !wuji_dpaudio_asked() && says("sound=0"));
    CHECK(sys("3") == ENODEV);
    light("  \x01\xe4 \n");
    CHECK(page->plug == 4 && !strcmp((const char *)page->name, "Display"));
    light("A\x7f" "B  ");
    CHECK(!strcmp((const char *)page->name, "A B"));
    light("0123456789abcdefgh");
    CHECK(!strcmp((const char *)page->name, "0123456789abcde"));
    watchRound();
    playOn();
    watchFor(500);
    light("Next");                                               // the plug of what plays is over
    CHECK(says("wanted=0"));
    page->start = page->plug - 1;
    CHECK(sheng_audio_request(ShengAudioStartDisplay) && says("wanted=0"));
    CHECK(!sys("0") && !page->plug && !wuji_dpaudio_asked());
    watchFor(400);
    CHECK(!dpHolds() && !gSounds);

    beginDp("off: a monitor, a plug-in, and not one packet", false);
    light();
    watchFor(2000);
    CHECK(!page->plug && start() && !gSounds && dp.tokens.empty() && wuji_dpaudio_released() && quietBut({"monitor '"}));

    beginDp("another width while it plays: closed and opened again");
    watchRound(); playOn(); watchFor(500);
    CHECK(!sys("7"));
    watchFor(1500);
    CHECK(names() == DP_UP DP_DOWN DP_UP && dp.portBits == 32 && musicGood(30000) && page->plug == 1);

    // ---- kern.wuji_dpaudio ----
    beginDp("the values, and who may", false);
    for (const char *bad : {"1", "5", "", "66", "x", "6x", "-"}) CHECK(sys(bad) == EINVAL);
    hostRoot = false;
    CHECK(sys("6") == EPERM && !page->plug);
    hostRoot = true;
    CHECK(sys("3") == ENODEV && sys("4") == ENODEV && dp.tokens.empty());
    CHECK(!sys("8") && wuji_dpaudio_select() && !sys("9") && !wuji_dpaudio_select());

    beginDp("a display that is none: macOS' side alone, for 60 s", false);
    CHECK(!sys("2") && page->plug == 1 && !strcmp((const char *)page->name, "Display test") && !page->uid && sys("2") == EBUSY && !wuji_dpaudio_asked());
    playOn();
    serveFor(30000);
    CHECK(says("state=test display") && dp.tokens.empty() && says("late=0 ") && page->ring == ShengAudioRingOpen);
    playOff(); serveFor(1000); playOn(); serveFor(1000);
    CHECK(page->plug == 1);
    serveFor(29000);
    CHECK(!page->plug && dp.tokens.empty() && count("the test is over: 58") == 1 && says("wanted=0") && says("late=0 ") && !wuji_audio_busy());
    CHECK(!sys("2") && page->plug == 2 && !sys("6"));
    light();                                                     // a real one takes its place
    CHECK(page->plug == 3 && !strcmp((const char *)page->name, "RV100 Max") && says("wanted=0"));
    watchRound(); playOn(); watchFor(1000);
    CHECK(musicGood(20000));

    for (const char *v : {"3", "4"}) {
        beginDp("a tone: left, then right, and everything back", false);
        light();
        CHECK(sys(v) == ETIMEDOUT && dp.tokens.empty());          // nobody gives the controller
        for (unsigned i = 0; i < 60; ++i) at(i * 100, watchRound);
        const uint64_t from = gNow;
        at(1500, [] {CHECK(dp.stream.started && page->ring == ShengAudioRingShut);});     // the tone does not come out of the ring
        CHECK(sys(v) == 0 && gNow - from < 3500 && gNow - from > 2500 && names() == DP_UP DP_DOWN && !dpHolds() && dp.portBits == (*v == '3' ? 16 : 32));
        size_t left = 0, right = 0, both = 0, firstRight = 0, lastLeft = 0, first = 0;
        int peak = 0;
        for (size_t i = 0; i < dp.played.size(); ++i) {
            const int16_t l = (int16_t)dp.played[i], r = (int16_t)(dp.played[i] >> 16);
            if (l && !left++) first = i;
            if (r && !right++) firstRight = i;
            if (l) lastLeft = i;
            both += l && r;
            peak = std::max(peak, std::max(abs(l), abs(r)));
            if (i) CHECK(abs(l - (int16_t)dp.played[i - 1]) < 600 && abs(r - (int16_t)(dp.played[i - 1] >> 16)) < 600);   // no click
        }
        CHECK(!both && left > 45000 && left < 48001 && right > 45000 && right < 48001 && lastLeft < firstRight && peak == 4125 && first >= 23990 && !dp.played.back());
        serveFor(300);
        CHECK(!gSounds && says("test=0") && says("peak=4125") && !page->plug);
    }
    beginDp("a tone while macOS plays: refused; the monitor pulled in a tone; the controller does not take it; and the music after a tone");
    watchRound(); playOn(); watchFor(500);
    CHECK(sys("3") == EBUSY);
    playOff();
    watchFor(5500);
    for (unsigned i = 0; i < 9; ++i) at(i * 100, watchRound);
    at(1000, [] {wuji_dpaudio_absent();});
    CHECK(sys("3") == ENODEV && !dpHolds() && pull());
    light();
    at(200, [] {wuji_dpaudio_failed();});
    CHECK(sys("3") == EIO && !page->plug && !wuji_dpaudio_asked() && says("does not take it"));
    for (unsigned i = 0; i < 60; ++i) at(i * 100, watchRound);
    CHECK(sys("3") == 0 && !page->plug);                         // a tone may be tried for all that
    CHECK(!sys("6") && page->plug);
    playOn();
    watchFor(1500);
    CHECK(musicGood(30000));

    beginPlaying("no sleep while the DSP has it");
    CHECK(wuji_audio_sleep(2000) == ETIMEDOUT);
    wuji_audio_resume();
    CHECK(dark() && !wuji_audio_sleep(3000) && wuji_audio_still());
    wuji_audio_resume();
    serveFor(500);

    beginPlaying("the audio server's helper ends in the middle of it");
    gMusic = false;
    ask(ShengAudioStopDisplay);
    watchFor(5500);
    CHECK(!dpHolds() && page->plug == 1);
}

int main(int argc, char **argv) {
    gVerbose = getenv("VERBOSE") != nullptr;
    if (argc == 3 && !strcmp(argv[1], "trace")) return trace((uint32_t)strtoul(argv[2], nullptr, 0));
    gOldPlugIn = argc == 2 && !strcmp(argv[1], "old");
    if (!getenv("ONLY_DP") && !gOldPlugIn) scenarios();
    dpScenarios();
    printf("wuji_dpaudio_host: all scenarios passed\n");
    return 0;
}
