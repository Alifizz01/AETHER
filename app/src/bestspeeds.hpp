#pragma once
// The two speeds the old UI marked on the power curve: best endurance and best range.
// Port of the two buttons in archive/python/aether/studio/web/plane.js (function `best`).
#include "aether/fixedwing.hpp"

struct BestSpeeds {
    bool ok = false;  // false when no sweep point qualifies for endurance or for range
    double vEndurance = 0, pEndurance = 0;  // m/s, W (pack power)
    double vRange = 0, pRange = 0;          // m/s, W
};

// pts: the sweep points the chain can hold, with v at least 1.2 x stall (the stall margin of the old UI).
// Best endurance: least pack power. Best range: least pack power per ground metre, p / (v - headwind), among
// the points with v > headwind + 0.5 (a headwind pushes the best range to a higher airspeed).
// Ties keep the first (lowest) speed, as the JS reduce does.
inline BestSpeeds bestSpeeds(const aether::Sweep& sw, double headwindMs)
{
    BestSpeeds out;
    const aether::SweepPoint* e = nullptr;
    const aether::SweepPoint* r = nullptr;
    for (const aether::SweepPoint& p : sw.points) {
        if (!p.p_pack_in || p.v < 1.2 * sw.v_stall_ms) continue;
        if (!e || *p.p_pack_in < *e->p_pack_in) e = &p;
        if (p.v > headwindMs + 0.5 && (!r || *p.p_pack_in / (p.v - headwindMs) < *r->p_pack_in / (r->v - headwindMs))) r = &p;
    }
    if (!e || !r) return out;
    out.ok = true;
    out.vEndurance = e->v;
    out.pEndurance = *e->p_pack_in;
    out.vRange = r->v;
    out.pRange = *r->p_pack_in;
    return out;
}
