/* Synthetic parameter-store exercise only. No executable image handling. */
#ifndef T6_LOAD10_H
#define T6_LOAD10_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { L10_SLOT_BYTES = 64, L10_NONE = 2 };
typedef struct {
    uint32_t image_id, profile, software, mass_kg, period_us, cap_N;
    uint32_t revision;
} L10Config;

typedef struct { uint8_t slot[2][L10_SLOT_BYTES]; } L10Store;
enum { L10_LANES = 3 };
typedef struct { L10Store lane[L10_LANES]; } L10Triplex;
typedef struct {
    uint32_t revision[L10_LANES]; /* zero when no record can be selected */
    unsigned unavailable, trial, mismatch; /* bit 0 = P1, bit 2 = P3 */
    bool matches;
} L10Review;
typedef struct {
    uint32_t active;
    bool running;
    bool trial;
    L10Config selected;
} L10Boot;

/* For an isolated host simulation only. Zero the volatile boot state on
 * simulated power loss. Initialize a new blank store with l10_factory. */
#ifdef __cplusplus
extern "C" {
#endif
L10Config l10_default(void);
bool l10_compatible(const L10Config *cfg);
bool l10_factory(L10Store *store, L10Boot *boot);
bool l10_stage(L10Store *store, const L10Boot *boot, const L10Config *cfg,
               size_t write_budget);
bool l10_boot(L10Store *store, L10Boot *boot);
bool l10_accept(L10Store *store, L10Boot *boot);
/* Preview one cold selection per RAM snapshot. Never spend a trial or
 * confirm an update. The nonzero planned revision is a trusted input. */
L10Review l10_review(const L10Triplex *stores, uint32_t planned);
bool l10_startup(void);
#ifdef __cplusplus
}
#endif
#endif
