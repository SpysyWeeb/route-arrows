// The arrow engine's side on the game (line_core.h is the engine). Not a header: route_probe.cpp includes this text inside its namespace,
// where the arrows' tick begins.
//
// Once a tick lineStep() asks the game for what the engine needs, calls tick(), and says what came of it. The engine's ground is the game's,
// and its icons are the game's own chevrons (icons.inc). Then: how the arrows start and end, their tick and the State row's text.

static_assert(line::kReadMost == line::kLongMost && line::kSlots == probe::kRouteSlots &&
                  line::kRouteKinds == kRouteKinds && line::kRecordsMost <= kIconSlots - int(kIconSpare),
              "the engine takes all that is read, and has no more arrows than the game has icons to spare");
static_assert(sizeof(line::Entry) == 16, "an entry of the game's turn list");
static_assert(line::kPlacesMost >= probe::kArrowReachMost / probe::kArrowSpacingLeast + line::kFarKeep + 2, "the row holds every place there can be");

constexpr double kTurnsAskEvery = 1.0;  // s: Windows is asked about the memory of a turn list this often at most
constexpr double kHintsSayEvery = 5.0;  // s between two lines of the log that the hints came or went
constexpr double kLineSayEvery = 10.0;  // s between two of the log's lines about how the line does

constexpr const char* kTableNames[] = {"points of a read", "points of a line", "samples", "lines in the pool", "lane steps", "wide pairs", "seas",
                                       "decision points", "turn list", "looks", "changes", "pieces", "hurries", "generations", "news", "arrows"};
static_assert(sizeof kTableNames / sizeof *kTableNames == line::kTables);

struct Live {
    line::State state;
    line::Inputs in;
    line::Outputs out;
    line::LongRead read;     // the route, as this tick read it,
    double reads;            // ...so far ahead: with gaps on purpose farther than the arrows reach, m
    struct Icon {            // an arrow's icon: the game's slot, -1 when it has none; the place last written, by which it is known as ours
        int slot;
        float at[3];
    } icons[line::kRecordsMost], hintIcons[line::kHintRecords];
    line::Hints hints;
    line::WholeRoute whole;  // for them, read when they look
    uint64_t slotAt;         // the route's slot in the game's memory; 0: none
    double hintsSaid;        // when the log last said that they came or went,
    bool hintsOut;           // ...and which
    bool inside;             // the engine is at work. Found set as a step begins, the last one died and may have left it half written
    double last;             // when it had its last tick; negative: none since the start
    bool wasHeld;            // ...and that was a held one
    double turnsAsked;       // when Windows was last asked about a turn list's memory
    // what the log knows
    int iconsWere;           // out behind the last tick
    bool listed, relisted;   // whether the line had a turn list; that this has changed since the line came
    bool isShort, lost;      // the game had no icon to spare; it took one away
    uint16_t full;           // the tables that filled, a bit each
};
// All zeros in the plugin's file, so that it takes no room there
static_assert(std::is_trivially_default_constructible_v<Live>);
Live g_live;

// What the log's lines count: since the last one, and since the arrows' start
struct LineCount {
    double since, worst, sum;  // s; the last two of the steps
    int ticks;
    int lines, changes;        // the most in use at a time
    int probes, made, lost;
};
LineCount g_lineWindow{}, g_lineTotal{};

// ---- the icons ----------------------------------------------------------------------------------------------------------------
IconDesc lineChevron(const line::Pose& p) {
    return chevronDesc(probe::chevronPose({float(p.at.x), float(p.at.y), float(p.at.z)}, {float(p.way.x), float(p.way.y), 0.f},
                                          {float(p.at.z), float(p.along), float(p.across)}, float(p.size), float(p.tilt), float(p.thick)));
}

// The engine's icon port (line_draw.h). Nothing is called or written for an icon before iconOurs says that it is ours still
struct LineIcons {
    Live::Icon* icons;  // the arrows' or the hints'

    bool ours(int i) {  // (one that is not is forgotten)
        Live::Icon& c = icons[i];
        if (!iconOurs(c.slot, c.at)) c.slot = -1;
        return c.slot >= 0;
    }

    bool start() { return g_iconSlotsWritable; }
    line::Answer create(int i, const line::Pose& pose, double share) {
        unsigned inUse = 0;
        if (!iconRoom(&inUse)) return line::Answer::refused;
        alignas(16) const IconDesc d = lineChevron(pose);
        const int slot = iconCreate(d);
        if (slot < 0) return line::Answer::refused;
        icons[i] = {slot, {d.at[0], d.at[1], d.at[2]}};  // (at once: should a later call die, it is still known)
        iconState(slot, kIconShown);
        iconNumber(slot, float(pose.size));
        iconFade(slot, float(share));
        return line::Answer::ok;
    }
    line::Answer write(int i, const line::Pose& pose) {
        alignas(16) const IconDesc d = lineChevron(pose);
        if (!ours(i) || !iconMove(icons[i].slot, d)) return line::Answer::lost;
        std::copy(d.at, d.at + 3, icons[i].at);
        return line::Answer::ok;
    }
    line::Answer size(int i, double metres) {
        if (!ours(i)) return line::Answer::lost;
        iconNumber(icons[i].slot, float(metres));
        return line::Answer::ok;
    }
    line::Answer strength(int i, double share) {
        if (!ours(i)) return line::Answer::lost;
        iconFade(icons[i].slot, float(share));
        return line::Answer::ok;
    }
    line::Answer pulse(int i, double metres) {
        if (!ours(i)) return line::Answer::lost;
        iconState(icons[i].slot, kIconPulse);
        iconNumber(icons[i].slot, float(metres));
        return line::Answer::ok;
    }
    line::Answer alive(int i) { return ours(i) ? line::Answer::ok : line::Answer::lost; }
    void remove(int i) {
        if (ours(i)) iconRemove(icons[i].slot);
        icons[i].slot = -1;
    }
};

template <size_t kMany>
int iconsOut(const Live::Icon (&icons)[kMany]) {
    return int(std::count_if(std::begin(icons), std::end(icons), [](const Live::Icon& c) { return c.slot >= 0; }));
}
int lineIconsOut() { return iconsOut(g_live.icons) + iconsOut(g_live.hintIcons); }
// The game has no icon to spare: it refused one, or there are as many arrows as what it leaves to us
bool lineShort() {
    const line::Outputs& out = g_live.out;
    const auto stay = std::count_if(out.arrows.begin(), out.arrows.end(), [](const line::ArrowNow& a) { return !a.leaves; });
    return g_live.state.drawer.refused || int(stay) + out.waiting >= line::kIcons - line::kSpare - g_live.in.icons;
}
// Every icon goes, by the plugin's own table: what the engine knows of them may be half written. -> how many there were
int lineIconsAway() {
    int n = 0;
    const auto away = [&n](LineIcons icons, int many) {
        for (int i = 0; i < many; ++i) {
            n += icons.ours(i);
            icons.remove(i);
        }
    };
    away({g_live.icons}, line::kRecordsMost);
    away({g_live.hintIcons}, line::kHintRecords);
    return n;
}

// ---- the engine's start ---------------------------------------------------------------------------------------------------------
// No engine, and no icon known
void lineReset() {
    std::memset(static_cast<void*>(&g_live), 0, sizeof g_live);
    for (Live::Icon& c : g_live.icons) c.slot = -1;
    for (Live::Icon& c : g_live.hintIcons) c.slot = -1;
}
// It begins from nothing. All of it was touched once then: no later tick meets a page of it for the first time
void lineStart() {
    Live& s = g_live;
    lineReset();
    s.last = -1;
    LineIcons icons{s.icons};
    s.hints.start();
    line::start(s.state, s.out, icons);  // (it cannot refuse: startArrows has seen that the slots can be written)
}

// ---- what the engine gets ---------------------------------------------------------------------------------------------------------
// The turn list of the slot at `slotAt`. It lies elsewhere in memory, and moves. -> its entries
int lineTurns(uint64_t slotAt, line::Entry* to, double now) {
    int32_t count = 0;
    uint64_t at = 0;
    if (!readVal(slotAt + line::kSlotTurnsAt, &count) || !readVal(slotAt + line::kSlotTurnsPointerAt, &at) || count <= 0 || !at) return 0;
    const int n = std::min(int(count), line::kTurnsMost);
    const size_t bytes = size_t(n) * sizeof *to;
    if (!probe::regionHolds(g_regions, at, bytes)) {  // readMem would ask Windows
        if (now - g_live.turnsAsked < kTurnsAskEvery) return 0;
        g_live.turnsAsked = now;
    }
    return readMem(at, to, bytes) ? n : 0;
}

// The route of slot k, which lies at `at`; 0: the game's slots were not found. ok: it could be read, and nothing changed meanwhile. A slot in
// which lookSlot found no route holds none, and neither does one other than the waypoint's that begins far from the car
void lineRoute(int k, uint64_t at, double now) {
    Live& s = g_live;
    line::Inputs& in = s.in;
    line::Route& r = in.route;
    const line::LongMeta& read = s.read.meta;
    const auto close = [&](int slot) { return slot == 0 || line::dist(in.slots[slot].first, in.car.at) <= line::kSlotNear; };
    float p[4] = {};
    s.slotAt = at;
    r.slot = k;
    r.ok = r.whole = r.ends = false;
    r.count = r.n = r.turns = 0;
    r.end = {};
    if (at) {
        line::readLong(s.read, at + line::kSlotCountAt, at + line::kSlotPointsAt, s.reads + line::kReadBeyond,
                       [](uint64_t from, void* to, size_t bytes) { return readMem(from, to, bytes); });
        r.ok = read.countAfter >= 0 && !(read.flags & line::kLongDiffered) && read.flags != line::kStopFailed;
    }
    if (r.ok && read.countBefore >= 2 && in.slots[k].count && close(k)) {
        r.count = read.countBefore;
        for (; r.n < read.n; ++r.n) {
            std::memcpy(p, &s.read.pts[r.n], sizeof p);
            if (!saneGps(p)) break;
            r.points[r.n] = {p[0], p[1], p[2]};
        }
        r.whole = r.n == r.count;
        r.ends = readMem(at + line::kSlotPointsAt + sizeof p * size_t(r.count - 1), p, sizeof p) && saneGps(p);
        if (r.ends) r.end = {p[0], p[1], p[2]};
        r.turns = lineTurns(at, r.list, now);
    }
}

// The whole route of that slot, for the hints: every point up to the first that makes no sense
void lineWhole() {
    line::WholeRoute& to = g_live.whole;
    const uint64_t at = g_live.slotAt;
    int32_t count = 0, after = 0;
    to.n = 0;
    to.ok = at && readVal(at + line::kSlotCountAt, &count) && count >= 2 && count <= line::kWholeMost;
    float p[64][4];
    for (bool sane = true; to.ok && sane && to.n < count;) {
        const int from = to.n, n = std::min(count - from, int(std::size(p)));
        to.ok = readMem(at + line::kSlotPointsAt + sizeof p[0] * size_t(from), p, sizeof p[0] * size_t(n));
        for (int i = 0; i < n && to.ok && (sane = saneGps(p[i])); ++i) to.points[to.n++] = {p[i][0], p[i][1], p[i][2]};
    }
    to.ok = to.ok && readVal(at + line::kSlotCountAt, &after) && after == count;
}

Entity g_follows;  // what the arrows follow: a line that feels for walls passes through it

// Everything the engine gets in this tick. A tick without a player, or on a paused game, is a held one: in.runs stays false
void lineInputs(double now) {
    Live& s = g_live;
    line::Inputs& in = s.in;
    in.now = now;
    in.runs = false;
    if (!(frameTime() > 0.f)) return;
    const Entity ped = playerPed();
    if (!ped.valid()) return;
    const Entity car = g_follows = mover(ped);
    const Vector3 at = coords(car);
    const float place[3] = {at.x, at.y, at.z};
    if (!saneGps(place)) return;  // a car on no map counts as a pause: the engine's steps along the line end only on one
    in.runs = in.hasCar = true;

    // The menu's rows, the four slots, and the one the engine asked for: before it names one, the one that it would
    bool wanted[kRouteKinds];
    for (int k = 0; k < kRouteKinds; ++k) {
        const Settings& r = g_sets[k];
        wanted[k] = r.arrows;
        in.rows[k] = {r.arrows, r.vehicleOnly, r.colour, r.pulse, r.lead, r.lane, r.size, double(r.reach), double(r.tilt), double(r.spacing),
                      double(r.hintsWithin), double(r.stoppedAfter), double(r.transparency), double(r.thickness), r.wider, r.turnsOnly};
    }
    uint64_t first = 0, slotAt[line::kSlots] = {};
    int slots = 0;
    if (!gpsSlots(&first, &slots)) slots = 0;
    for (int k = 0; k < line::kSlots; ++k) {
        in.slots[k] = {};
        if (k >= slots) continue;
        const SlotLook l = lookSlot(first, k);
        slotAt[k] = l.at;
        in.slots[k] = {l.count, l.kind, {l.first.x, l.first.y, l.first.z}};
    }
    int k = s.out.slot;
    if (k == line::kNoSlot) k = std::max(line::chooseSlot(line::kNoSlot, in.slots, wanted, {at.x, at.y, at.z}, false), 0);
    // The rows that count are those of the line's kind; without a line, of that slot's
    const int kind = s.state.keeper.there ? s.state.keeper.line.kind : line::kindOf(k, in.slots[k].kind);
    const Settings& set = g_sets[kind];
    in.reach = solo::reachOf(set);
    s.reads = in.reach + line::farther(in.rows[kind]);

    probe::V3 forward{};
    const bool aims = forwardOf(car, &forward) && std::isfinite(forward.x) && std::isfinite(forward.y) && std::isfinite(forward.z);
    const float nose = carNose(car);
    in.car = {{at.x, at.y, at.z}, aims, {forward.x, forward.y}, car != ped && inAir(car), car == ped, nose, float(probe::goneAt(nose, set.size))};

    lineRoute(k, slotAt[k], now);

    probe::Beat beat;
    const bool music = set.pulse == kPulseMusic, onBeat = music && readBeat(&beat);
    if (music) logBeat(onBeat ? &beat : nullptr, now);
    in.beat = {onBeat, beat.toNext, beat.bpm, beat.inBar};

    uint32_t inUse = 0;  // (not to be read: the last one that could be stays)
    if (readVal(g_base + kIconsInUseRva, &inUse)) in.icons = std::max(int(std::min(inUse, uint32_t(kIconSlots))) - lineIconsOut(), 0);
    in.touched = g_rowsTouched;
    in.resumed = s.last >= 0 && (s.wasHeld || probe::gapBefore(s.last, now) > 0);
}

// The engine's ground port, and the hints': the game's
bool lineGround(double x, double y, double top, double* z, double* gx, double* gy) {
    float at = 0;
    probe::V3 n{};
    const bool found = groundAt(float(x), float(y), float(top), &at, &n), road = found && probe::roadNormal(n);
    *z = found ? at : 0;
    *gx = road ? float(-double(n.x) / n.z) : 0;
    *gy = road ? float(-double(n.y) / n.z) : 0;
    return found;
}

// The engine's wall port: from the road under the place, kFeelOver above it and along its slope, kFeels to each side. What is lower, a curb
// or a bump, is no wall. A call that died leaves g_feelIn set: from the next tick on the game is not asked again
constexpr double kFeelOver = 0.5, kFeelSlope = 0.3;  // m; metres a metre at the most
bool g_feelIn = false, g_feelBroken = false;
double g_feltSaid = -10;
bool feelWalls(const line::P3& p, const line::P2& way, double* left, double* right) {
    double z, gx, gy;
    if (!lineGround(p.x, p.y, p.z + line::kAbove, &z, &gx, &gy) || std::fabs(z - p.z) > line::kWithin) return false;
    const Vector3 from = {float(p.x), float(p.y), float(z + kFeelOver), 0.f};
    g_feelIn = true;
    for (const int side : {1, -1}) {
        const double x = -way.y * side, y = way.x * side;
        const double rise = line::clamp(gx * x + gy * y, -kFeelSlope, kFeelSlope);
        const Vector3 to = {float(p.x + x * line::kFeels), float(p.y + y * line::kFeels), float(from.z + rise * line::kFeels), 0.f};
        double& metres = side > 0 ? *left : *right;
        if (!lineHits(from, to, g_follows, &metres)) metres = line::kFeels;
    }
    g_feelIn = false;
    if (std::min(*left, *right) < 1.5 && nowSec() - g_feltSaid >= 2) {
        g_feltSaid = nowSec();
        plog("line: a wall beside the route: %.2f m to the left, %.2f m to the right, at %.1f %.1f %.1f", *left, *right, p.x, p.y, z);
    }
    return true;
}
line::WallPort wallPort() {
    if (g_feelIn) {
        g_feelIn = false;
        g_feelBroken = true;
        plog("line: asking the game for a wall failed: the arrows lie on the route from now on, also beside one");
    }
    return g_feelBroken || !g_canFeel ? nullptr : feelWalls;
}

// ---- what the log says ---------------------------------------------------------------------------------------------------------------
const char* lineNews(line::What what) {
    using line::What;
    switch (what) {
        case What::newTail: return "the route goes another way far ahead: a new tail";
        case What::falls: return "no route any more: it goes";
        case What::asleep: return "asleep";
        case What::forgotten: return "forgotten";
        case What::foundAgain: return "the car is found on it again";
        case What::loop: return "the route makes a loop before it";
        case What::anotherRoad: return "the route is on another road: held out";
        default: return nullptr;
    }
}

// Behind a tick that was not held: what happened in it, and what is counted
void lineLog() {
    Live& s = g_live;
    const line::Outputs& out = s.out;
    const auto& keeper = s.state.keeper;
    const char* why = nullptr;
    for (const line::News& n : out.news) {
        if (n.what == line::What::first) why = "the first";
        else if (n.what == line::What::replaced) why = "in place of another";
        else if (n.what == line::What::kindChanged) why = "it was of another kind";
        else if (const char* said = lineNews(n.what)) plogHeld("line: %s", said);
    }
    if (keeper.there && (why || (keeper.line.listed != s.listed && !s.relisted))) {
        const line::Line& l = keeper.line;
        s.relisted = !why;
        s.listed = l.listed;
        const char* const kinds[kRouteKinds] = {"the waypoint's", "a mission's", "a race's"};
        char list[40] = "no turn list";
        if (l.listed) snprintf(list, sizeof list, "a turn list of %d entries", int(l.turns));
        plogHeld("line: %s route, slot %d, %d points: %s; %s; %.0f m of it read", kinds[l.kind], int(l.slot), int(l.count), list,
                 why ? why : l.listed ? "the list came" : "the list went", l.lastStation() - l.at[l.first].s);
    }
    for (int t = 0; t < line::kTables; ++t)
        if ((out.full & ~s.full) >> t & 1) plog("line: a table is full: %s", kTableNames[t]);
    s.full |= out.full;

    const int lost = s.iconsWere + out.creates - out.removes - out.icons;
    s.iconsWere = out.icons;
    if (lost && !s.lost) plog("line: the game took %d chevron(s) away (said once): made again", lost);
    const bool isShort = out.there && lineShort();
    if (isShort && !s.isShort) plog("line: the game has no chevron to spare (said once): %d are its own", int(s.in.icons));
    s.lost = s.lost || lost;
    s.isShort = s.isShort || isShort;
    if (const bool hints = s.hints.drawer.icons; hints != s.hintsOut && s.in.now - s.hintsSaid >= kHintsSayEvery) {
        s.hintsOut = hints;
        s.hintsSaid = s.in.now;
        if (hints) plog("line: the route passes near the car again, %.0f m on: %d hint(s)", s.hints.best - s.hints.me, int(s.hints.drawer.icons));
        else plog("line: no hint any more");
    }
    for (LineCount* c : {&g_lineWindow, &g_lineTotal}) {
        c->lines = std::max(c->lines, int(out.lines));
        c->changes = std::max(c->changes, int(out.changes));
        c->probes += out.probes;
        c->made += out.creates;
        c->lost += lost;
    }
}

// ---- the step ---------------------------------------------------------------------------------------------------------------------------
void lineStep(double now) {
    Live& s = g_live;
    if (s.inside) {
        const int away = lineIconsAway();
        lineStart();
        plog("line: the last tick did not end well: started anew, %d chevron(s) taken away", away);
    }
    lineInputs(now);
    LineIcons icons{s.icons}, hintIcons{s.hintIcons};
    s.inside = true;
    line::tick(s.state, s.in, s.out, lineGround, icons, wallPort());
    if (!s.out.held) {
        const bool looks = s.hints.looks(s.state, s.in);
        if (looks) lineWhole();
        s.hints.tick(s.state, s.in, looks ? &s.whole : nullptr, lineGround, hintIcons);
    }
    s.inside = s.out.full >> line::kPoolTable & 1;  // (only one line of the pool was left: the engine starts anew before it needs more)
    s.last = now;
    s.wasHeld = s.out.held;
    if (s.out.held) return;
    g_rowsTouched = false;
    if (s.state.keeper.there && s.state.keeper.line.kind != g_routeKind) followKind(s.state.keeper.line.kind);
    lineLog();
}

// ---- the arrows' start and end ------------------------------------------------------------------------------------------------------------
// Route arrows on; the tick lays them. Nothing calls into the game's icon code before its signatures have been checked: here, or, for the
// run's first call, in iconSweep. Returns why it refused, or null. Refused, it has not touched the colours: endArrows would not put them back.
const char* startArrows() {
    noteIconFault();
    if (g_iconBroken) return "a call into the game's icons failed earlier: not tried again until the game restarts";
    if (!iconSigsOk()) return "the game's icon code is not the one this was written for";
    g_iconSlotsWritable = checkIconSlots();
    if (!g_iconSlotsWritable) return "the game's icons cannot be moved in this session";
    g_routeKind = kRouteWaypoint;  // without the colour they still start, in the race's pink, with the kick
    g_kindHolds = setChevronKind(&probe::kIconPresets[inEffect().colour]) ? inEffect().colour : -1;
    g_hasForward = nativeExists(kForwardNative.id) != FALSE;
    g_canFeel = nativeExists(kRayNatives[R_LINE].id) && nativeExists(kRayNatives[R_RESULT].id);
    lineStart();
    g_arrowsOn = true;
    g_colourDirty = g_rowsTouched = false;
    g_beatTenths = -1;
    g_beatBeats = 0;
    g_beatSaidAt = -kBeatSayEvery;
    g_lineWindow = g_lineTotal = LineCount{};
    g_lineWindow.since = g_lineTotal.since = nowSec();
    for (int k = 0; k < kRouteKinds; ++k) logKindAtStart(k);
    plog("line: runs; the forward vector: the game %s; walls beside the road: %s; the icon slots can be written",
         g_hasForward ? "has it" : "does not have it", g_canFeel ? "it can be asked" : "it cannot be asked");
    return nullptr;
}

// Their end, by every way off (every kind's Show Arrows off, the guard's stop after faults, and arrowsTick after a fault in the game's
// icons): the chevron kind's colour names and kicks go back, and each chevron that is still ours goes at once (after a fault in the game's
// icons the calls do nothing, and the chevrons stay out until the game restarts or a plugin reload's next run takes them away). The kind
// goes first: it is memory only, and a removal that faults ends the tick with the arrows already off, so nothing later would come back for
// it. A plugin reload does not come here: arrowsUnloaded hides the chevrons, and the next run's first tick takes them away.
void endArrows(const char* why) {
    noteIconFault();
    if (!g_arrowsOn) return;
    g_arrowsOn = false;
    setChevronKind(nullptr);
    const int out = lineIconsAway();
    const LineCount& t = g_lineTotal;
    plog("route arrows: off (%s) after %.0f s: %d chevron(s) made, %d lost, %d probe(s); at most %d lines and %d changes; step worst %.3f ms, "
         "mean %.4f ms; %d page query(ies), %.3f ms in all; %d chevron(s) %s",
         why, nowSec() - t.since, t.made, t.lost, t.probes, t.lines, t.changes, t.worst * 1000.0, t.ticks ? t.sum / t.ticks * 1000.0 : 0.0,
         g_asksTotal.n, g_asksTotal.sum * 1000.0, out, g_iconBroken ? "left out until the game restarts" : "taken away");
}

#if !ROUTE_PENGVIN  // which never unloads a mod
// The plugin is being freed: ViceHook's plugin reload (Insert) frees every plugin with no notice but DllMain, so this is all that happens
// to arrows that are out. It runs in DllMain, under the loader lock, perhaps on a thread that is not the tick's, while the game's own
// threads go on: no call into the game, no native, no call into the engine, nothing that waits on the game. Each chevron of ours is hidden
// where it lies (strength 0, written as iconMove writes, so not after a fault) and the chevron kind goes back (memory only); the slots stay
// taken until the next run's first tick takes them away (iconSweep), or with no next run until the game restarts. Nothing is reset or
// freed: the game may be mid-frame, and the next run starts from nothing anyway.
void arrowsUnloaded() {
    probe::regionsDrop(g_regions);  // the regions kept may be gone by now
    noteIconFault();                // the last tick may have died inside a call: then nothing is written into the slots
    int out = 0, hidden = 0;
    const auto hide = [&](const Live::Icon& c) {
        if (!iconOurs(c.slot, c.at)) return;
        ++out;
        hidden += iconHide(c.slot);
    };
    for (const Live::Icon& c : g_live.icons) hide(c);
    for (const Live::Icon& c : g_live.hintIcons) hide(c);
    const bool back = setChevronKind(nullptr);
    plog("route arrows: unloaded with %d chevron(s) out: %d hidden, the chevron kind %s", out, hidden, back ? "put back" : "not put back");
}
#endif

// ---- the arrows' tick -------------------------------------------------------------------------------------------------------------------------
// Every tick while the route arrows are on, timed; a summary line every 10 s while a line is shown. A call into the game's icons that failed
// switches them off, with a corner message, as they would otherwise vanish unexplained; the next tick's start is refused for it
// (startArrows). A new colour is set at once, paused or not (memory only): the game looks the names up each time it uses them, so the
// chevrons out change colour where they lie. Refused, the kind keeps the colour it had, and the State row says so.
void arrowsTick(double now) {
    noteIconFault();
    if (!g_arrowsOn) return;
    if (g_iconBroken) {
        endArrows("a call into the game's icons failed");
        showNotification("Route Arrows off: a call into the game's icons failed (see the log)");
        return;
    }
    if (g_colourDirty) {
        g_colourDirty = false;
        const int want = inEffect().colour;
        if (setChevronKind(&probe::kIconPresets[want])) g_kindHolds = want;
    }
    const int asked = g_asksTotal.n;
    const double t0 = nowSec();
    lineStep(now);
    const double cost = nowSec() - t0;
    for (LineCount* c : {&g_lineWindow, &g_lineTotal}) {
        c->worst = std::max(c->worst, cost);
        c->sum += cost;
        ++c->ticks;
    }
    if (g_held.used && now - g_held.writtenAt >= kHeldEvery) heldOut();
    const int stepAsked = g_asksTotal.n - asked;
    if (g_asksFrom < 0 && stepAsked) g_asksFrom = now;
    if (!g_asksSaid && g_asksFrom >= 0 && now - g_asksFrom >= kAsksSayAfter) {
        g_asksSaid = true;
        const PageAsks& a = g_asksTotal;
        plog("route arrows: memory reads: %d page query(ies) so far took %.3f ms in all (the slowest %.3f ms); "
             "%d region(s) found readable are kept, and reads inside them ask nothing; this tick asked %d time(s)",
             a.n, a.sum * 1000.0, a.worst * 1000.0, probe::regionsHeld(g_regions), stepAsked);
    }
    LineCount& w = g_lineWindow;
    const line::Outputs& out = g_live.out;
    if (now - w.since < kLineSayEvery || !out.there || out.hidden) return;
    plog("line: %d arrows, %d waiting; in %.0f s: at most %d lines and %d changes, %d probe(s), %d chevron(s) made, %d lost; step worst "
         "%.3f ms, mean %.4f ms",
         int(out.icons), int(out.waiting), now - w.since, w.lines, w.changes, w.probes, w.made, w.lost, w.worst * 1000.0,
         w.sum / w.ticks * 1000.0);
    w = LineCount{};
    w.since = now;
}

// What the rows ask for, done. With every kind's Show Arrows off the line goes first, and then the arrows end; at once when the last step
// died. With one on they start once the guards have passed and the game holds our chevron kind, and a start that is refused logs one line,
// which the State row shows too, and is not tried again until a Show Arrows row is switched.
void followRows() {
    if (!solo::anyArrowsOn(g_sets)) {
        if (g_live.inside || g_live.out.hidden || !g_live.in.runs) endArrows("switched off");  // (in a pause nothing would fade)
        return;
    }
    if (g_arrowsOn || g_arrowsRefused || !g_iconsSeen) return;
    g_arrowsRefused = startArrows();
    if (g_arrowsRefused) plog("route arrows: not started: %s", g_arrowsRefused);
}

// ---- the State row -------------------------------------------------------------------------------------------------------------------------------

// Only At Turns has nothing to show, and it is known that no turn comes. (While a bend is still open it is not: then there are 0 arrows)
bool noTurn() {
    const Live& s = g_live;
    return g_sets[g_routeKind].turnsOnly && !s.out.icons && !s.out.waiting && !lineShort() && s.state.bends.sure >= s.out.station + s.in.reach;
}

// The State text. The arrows' count names the kind of the route they follow first: "Mission route: 48 arrows".
void stateText(char* out, size_t cap) {
    using line::Why;
    const line::Outputs& now = g_live.out;
    const char* colour = g_kindHolds == inEffect().colour ? ""
                         : g_kindHolds < 0              ? " (in the race's pink: see the log)"
                                                        : " (colour not changed: see the log)";
    const char* const hidden = now.why == Why::switchedOff ? "Show Arrows is off for this route"
                               : now.why == Why::onFoot    ? kOnFoot
                               : now.why == Why::stopped   ? kStopped
                                                           : nullptr;
    if (g_guard == 0) snprintf(out, cap, "Starting");
    else if (g_guard < 0) snprintf(out, cap, "Blocked: %s", g_blockReason);
    else if (!g_iconsSeen) snprintf(out, cap, "Waiting for the game");
    else if (!g_arrowsOn && g_arrowsRefused) snprintf(out, cap, "Not started: %s", g_arrowsRefused);
    else if (!g_arrowsOn) snprintf(out, cap, "Off");
    else if (!now.there || (now.why != Why::shown && !hidden)) snprintf(out, cap, "Waiting for a route%s", colour);
    else if (hidden) snprintf(out, cap, "Hidden: %s%s", hidden, colour);
    else if (noTurn()) snprintf(out, cap, "%s route: no turn in the next %d m%s", solo::kKindNames[g_routeKind].route, int(g_live.in.reach), colour);
    else snprintf(out, cap, "%s route: %d arrows%s%s", solo::kKindNames[g_routeKind].route, int(now.icons),
                  lineShort() ? ", the game has no chevron to spare" : "", colour);
}

