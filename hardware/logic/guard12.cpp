/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "guard12.h"

static bool has(unsigned pins, unsigned bits)
{
    return (pins & bits) == bits;
}

static bool ready(unsigned pins)
{
    return has(pins,G12_POWER | G12_WD | G12_MON);
}

static bool permit(const G12Frame *s, unsigned pins)
{
    return s->mode == G12_RUNNING && s->grant && ready(pins) && !has(pins,G12_ARM);
}

static uint8_t advance(uint8_t slot)
{
    return (uint8_t)((slot + 1u) % G12_PERIOD);
}

static void checkpoint(G12Frame *s, unsigned pins, bool window)
{
    bool arm = has(pins,G12_ARM);
    bool mark = has(pins,G12_DONE);
    bool change = s->mark != mark;
    s->grant = false;
    switch (s->mode) {
    case G12_WAIT_LOW:
        if (!arm && ready(pins)) {
            s->mark = mark;
            s->mode = G12_WAIT_ARM;
        }
        break;
    case G12_WAIT_ARM:
        if (!ready(pins)) s->mode = G12_WAIT_LOW;
        else if (change) s->mode = G12_LOCKED;
        else if (arm) s->mode = G12_RUNNING;
        break;
    case G12_RUNNING:
        if (!ready(pins) || arm || (window && s->slot >= 4u && s->slot <= 26u) ||
            (!window && s->slot == 34u) ||
            (change && (s->accepted || s->slot < G12_FIRST || s->slot > G12_LAST)) ||
            (!change && !s->accepted && s->slot >= G12_LAST)) {
            s->mode = G12_LOCKED;
            break;
        }
        if (change) {
            s->mark = mark;
            s->accepted = true;
        }
        s->grant = s->accepted && s->slot >= G12_OPEN && s->slot < G12_CLOSE;
        s->slot = advance(s->slot);
        if (!s->slot) s->accepted = false;
        break;
    default:
        s->mode = G12_LOCKED;
        break;
    }
}

static void witness(G12Witness *s, bool arm, bool observed)
{
    s->window = false;
    switch (s->mode) {
    case G12_WAIT_LOW:
        if (!arm && !observed) s->mode = G12_WAIT_ARM;
        break;
    case G12_WAIT_ARM:
        if (observed) s->mode = G12_LOCKED;
        else if (arm) s->mode = G12_RUNNING;
        break;
    case G12_RUNNING:
        /* A grant stuck high through the quiet part of a later period
         * latches the independent gate off, even if COM stops toggling. */
        if (arm || (observed && s->slot >= 4u && s->slot <= 26u) ||
            (!observed && s->slot == 34u)) {
            s->mode = G12_LOCKED;
        } else {
            s->window = s->slot >= G12_OPEN && s->slot < G12_CLOSE;
            s->slot = advance(s->slot);
        }
        break;
    default:
        s->mode = G12_LOCKED;
        break;
    }
}

unsigned g12_drive(G12State *s, unsigned pins)
{
    if (!s) return G12_FAULT | G12_WFAULT;
    if (pins > G12_ALL) {
        s->fast = G12Frame{.mode=G12_LOCKED};
        s->independent = G12Witness{.mode=G12_LOCKED};
        return G12_FAULT | G12_WFAULT;
    }
    if (!has(pins,G12_RESET_N)) {
        *s = G12State{};
        return 0;
    }
    if (s->fast.slot >= G12_PERIOD || s->fast.mode > G12_LOCKED)
        s->fast = G12Frame{.mode=G12_LOCKED};
    if (s->independent.slot >= G12_PERIOD || s->independent.mode > G12_LOCKED)
        s->independent = G12Witness{.mode=G12_LOCKED};
    /* Nonblocking semantics. The independent clock sees the old frame
     * register when both domains have an edge at the same instant. */
    bool prev_window = s->independent.mode == G12_RUNNING && s->independent.window && !has(pins,G12_ARM);
    if (has(pins,G12_WCLOCK)) witness(&s->independent,has(pins,G12_ARM),permit(&s->fast,pins));
    if (has(pins,G12_CLOCK)) checkpoint(&s->fast,pins,prev_window);
    unsigned out = (s->fast.mode == G12_LOCKED ? static_cast<unsigned>(G12_FAULT) : 0u) |
                   (s->independent.mode == G12_LOCKED ? static_cast<unsigned>(G12_WFAULT) : 0u);
    if (permit(&s->fast,pins)) out |= G12_FRAME;
    if (s->independent.mode == G12_RUNNING && s->independent.window && !has(pins,G12_ARM))
        out |= G12_WINDOW;
    if (has(out,G12_FRAME | G12_WINDOW) && ready(pins)) {
        out |= G12_QUAL;
        if (pins & G12_TX) out |= G12_GATE;
        if (pins & G12_REQ_A) out |= G12_A;
        if (pins & G12_REQ_B) out |= G12_B;
    }
    return out;
}
