/* One-process, all-or-none virtual transaction. No transport or actuation API. */
#include "endpoint10.h"
#include <float.h>
#include <limits.h>
#include <math.h>
#include <string.h>

static_assert(sizeof(double) == 8 && DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024,
               "requires binary64");
static_assert(UINT_MAX == UINT32_MAX, "requires 32-bit unsigned frame numbers");

enum { N = 6, CHANNELS = 5, VECTOR_BYTES = 48, COMMAND_CRC = 80, PERMIT_CRC = 40 };
typedef struct { uint8_t data[COMMAND_CRC + 4]; } Command;
typedef struct { uint8_t data[PERMIT_CRC + 4]; } Permit;
typedef struct {
    unsigned frame, epoch, votes, isolated;
    uint64_t release;
} Context;

/* Explicit byte encoding keeps structure padding out of the integrity check. */
static void put32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4U; ++i) p[i] = (uint8_t)(value >> (8U * i));
}

static uint32_t get32(const uint8_t *p)
{
    uint32_t value = 0U;
    for (unsigned i = 0; i < 4U; ++i) value |= (uint32_t)p[i] << (8U * i);
    return value;
}

static void put64(uint8_t *p, uint64_t value)
{
    put32(p, (uint32_t)value);
    put32(p + 4, (uint32_t)(value >> 32U));
}

static uint64_t get64(const uint8_t *p)
{
    return (uint64_t)get32(p) | ((uint64_t)get32(p + 4) << 32U);
}

static uint32_t crc(const uint8_t *p, unsigned size)
{
    uint32_t value = UINT32_MAX;
    for (unsigned i = 0; i < size; ++i) {
        value ^= p[i];
        for (unsigned j = 0; j < 8U; ++j)
            value = (value >> 1U) ^ ((value & 1U) ? UINT32_C(0xedb88320) : 0U);
    }
    return ~value;
}

static bool authorized(unsigned votes)
{
    return votes == 3U || votes == 5U || votes == 6U || votes == 7U || votes == 24U;
}

static bool bounded(const double v[N], unsigned isolated)
{
    if (isolated > 63U) return false;
    for (unsigned i = 0; i < N; ++i) {
        if (!isfinite(v[i]) || v[i] < 0.0 || v[i] > 10000.0) return false;
        if ((isolated & (1U << i)) != 0U && v[i] != 0.0) return false;
    }
    return true;
}

static void header(uint8_t *p, const Context *ctx)
{
    put32(p, ctx->frame);
    put32(p + 4, ctx->epoch);
    put32(p + 8, ctx->votes);
    put32(p + 12, ctx->isolated);
}

/* Independent permit stream in the model. Never derive a permit from a received command. */
static void grant(Permit *permit, const Context *ctx, unsigned station, unsigned fault)
{
    uint8_t *p = permit->data;
    header(p, ctx);
    put32(p + 16, station);
    put32(p + 20, fault == E10_DENY ? 0U : 1U);
    put64(p + 24, ctx->release + 500U);
    put64(p + 32, ctx->release + 4500U);
    put32(p + PERMIT_CRC, crc(p, PERMIT_CRC));
    if (fault == E10_BAD_PERMIT) p[20] ^= 1U;
}

static unsigned check_permit(const Permit *permit, const Context *ctx, unsigned station,
                             uint64_t now)
{
    const uint8_t *p = permit->data;
    if (crc(p, PERMIT_CRC) != get32(p + PERMIT_CRC)) return E10_INTEGRITY;
    if (get32(p) != ctx->frame || get32(p + 4) != ctx->epoch ||
        get32(p + 8) != ctx->votes || get32(p + 12) != ctx->isolated ||
        get32(p + 16) != station || get32(p + 20) != 1U) return E10_PERMISSION;
    if (now < get64(p + 24) || now >= get64(p + 32)) return E10_TIME;
    return E10_OK;
}

static void encode(Command *cmd, const Context *ctx, unsigned station, unsigned channel,
                   const double v[N], unsigned fault)
{
    uint8_t *p = cmd->data;
    header(p, ctx);
    put32(p + 16, station);
    put32(p + 20, channel);
    for (unsigned i = 0; i < N; ++i) {
        uint64_t bits;
        memcpy(&bits, &v[i], sizeof bits);
        put64(p + 24U + 8U * i, bits);
    }
    put64(p + 72, ctx->release);
    /* Validly resealed disagreements test more than random transmission errors. */
    if (fault == E10_REPLAY) put32(p, ctx->frame - 1U);
    if (fault == E10_ISOLATION) put32(p + 12, ctx->isolated ^ 1U);
    if (fault == E10_WRONG_SOURCE) put32(p + 20, CHANNELS);
    if (fault == E10_SPLIT || fault == E10_CHANNEL_SPLIT) {
        unsigned i = 0U;
        while (i < N && (ctx->isolated & (1U << i)) != 0U) ++i;
        if (i == N) {
            p[31] ^= 128U; /* All zeros. Even a signed-zero bit difference is observable. */
        } else {
            const double different = v[i] == 0.0 ? 1.0 : 0.0;
            uint64_t bits;
            memcpy(&bits, &different, sizeof bits);
            put64(p + 24U + 8U * i, bits);
        }
    }
    put32(p + COMMAND_CRC, crc(p, COMMAND_CRC));
    if (fault == E10_CORRUPT) p[24] ^= 1U;
}

static unsigned receive(const Command *cmd, const Context *ctx, unsigned station,
                        unsigned channel, unsigned *seen, double agreed[N])
{
    const uint8_t *p = cmd->data;
    if (crc(p, COMMAND_CRC) != get32(p + COMMAND_CRC)) return E10_INTEGRITY;
    if (get32(p) != ctx->frame || get64(p + 72) != ctx->release) return E10_SEQUENCE;
    if (get32(p + 4) != ctx->epoch || get32(p + 8) != ctx->votes ||
        get32(p + 12) != ctx->isolated || get32(p + 16) != station ||
        get32(p + 20) != channel || (ctx->votes & (1U << channel)) == 0U)
        return E10_AUTHORITY;
    if ((*seen & (1U << channel)) != 0U) return E10_DUPLICATED;
    double candidate[N];
    for (unsigned i = 0; i < N; ++i) {
        const uint64_t bits = get64(p + 24U + 8U * i);
        memcpy(&candidate[i], &bits, sizeof bits);
    }
    if (*seen != 0U && memcmp(agreed, candidate, VECTOR_BYTES)) return E10_DISAGREEMENT;
    if (!bounded(candidate, ctx->isolated)) return E10_BOUNDS;
    memcpy(agreed, candidate, VECTOR_BYTES);
    *seen |= 1U << channel;
    return E10_OK;
}

static unsigned stage(const Context *ctx, const double original[N], unsigned station,
                      unsigned fault, double result[N])
{
    Permit permit;
    grant(&permit, ctx, station, fault);
    uint64_t arrival = ctx->release + 1000U + 50U * station;
    if (fault == E10_EXPIRED) arrival = ctx->release + 4500U;
    if (fault == E10_EARLY) arrival = ctx->release + 499U;
    unsigned status = check_permit(&permit, ctx, station, arrival);
    if (status != E10_OK) return status;
    unsigned seen = 0U;
    for (unsigned channel = 0; channel < CHANNELS; ++channel) {
        if ((ctx->votes & (1U << channel)) == 0U) continue;
        if (fault == E10_DROP && seen != 0U) continue;
        Command cmd;
        unsigned event = fault;
        if (fault == E10_CHANNEL_SPLIT && seen == 0U) event = E10_NORMAL;
        encode(&cmd, ctx, station, channel, original, event);
        status = receive(&cmd, ctx, station, channel, &seen, result);
        if (status != E10_OK) return status;
        if (fault == E10_DUPLICATE)
            return receive(&cmd, ctx, station, channel, &seen, result);
    }
    if (seen != ctx->votes) return E10_MISSING;
    return check_permit(&permit, ctx, station, ctx->release + 3000U);
}

static bool reject(E10State *s, unsigned reason)
{
    s->reason = reason;
    s->accepted_mask = 0U;
    s->latched = true;
    return false;
}

void e10_reset(E10State *s)
{
    if (s != NULL) *s = E10State{ .initialized = true };
}

bool e10_step(E10State *s, unsigned frame, unsigned votes, unsigned isolated,
              const double input[6], unsigned fault, double output[6])
{
    if (s == NULL) return false;
    if (s->latched) return false; /* Retain first fault for diagnosis. */
    if (!s->initialized || !input || !output || fault > E10_CHANNEL_SPLIT)
        return reject(s, E10_ARGUMENT);
    if (frame != s->next || frame == UINT_MAX) return reject(s, E10_SEQUENCE);
    if (!authorized(votes)) return reject(s, E10_AUTHORITY);
    if (!bounded(input, isolated)) return reject(s, E10_BOUNDS);
    const bool changed = votes != s->votes || isolated != s->isolated;
    if (changed && s->epoch == UINT_MAX) return reject(s, E10_SEQUENCE);
    const Context ctx = {frame, s->epoch + (changed ? 1U : 0U), votes, isolated,
                         (uint64_t)frame * UINT64_C(5000)};
    double pending[N][N];
    for (unsigned k = 0; k < N; ++k) {
        /* Faults target the last station, after five have prepared. */
        const unsigned event = k == N - 1U ? fault : static_cast<unsigned>(E10_NORMAL);
        const unsigned status = stage(&ctx, input, k, event, pending[k]);
        if (status != E10_OK) return reject(s, status);
        if (k != 0U && memcmp(pending[0], pending[k], VECTOR_BYTES))
            return reject(s, E10_DISAGREEMENT);
    }
    if (memcmp(input, pending[0], VECTOR_BYTES)) return reject(s, E10_DISAGREEMENT);
    /* One caller, one publication point. No caller-visible writes during prepare. */
    memcpy(output, pending[0], VECTOR_BYTES);
    s->next = frame + 1U;
    ++s->committed;
    s->votes = votes;
    s->isolated = isolated;
    s->epoch = ctx.epoch;
    s->accepted_mask = 63U;
    s->reason = E10_OK;
    return true;
}
