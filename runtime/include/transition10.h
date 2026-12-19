/* Offline graph screening only. No flight commands or actuator interface. */
#ifndef T6_TRANSITION10_H
#define T6_TRANSITION10_H
#include <stdbool.h>
#include <stdint.h>

enum {
    TR10_FAILURES=6, TR10_ALL=63, TR10_NODES=12, TR10_EDGES=36,
    TR10_LABELS=32, TR10_NONE=255
};
typedef enum {
    TR10_PASS, TR10_FORMAT, TR10_UNKNOWN, TR10_CYCLE,
    TR10_NO_EXIT, TR10_FRONTIER_FULL
} Tr10Reason;
typedef struct {
    uint32_t power_kw, energy_kj, clearance_cm;
} Tr10Budget;
typedef struct {
    bool terminal;
    unsigned known_mask, exit_mask;
    Tr10Budget after_loss[TR10_FAILURES];
} Tr10Node;
typedef struct {
    unsigned from, to;
    unsigned aero_known_mask, allowed_mask;
    uint32_t peak_kw[TR10_FAILURES], energy_kj[TR10_FAILURES], loss_cm[TR10_FAILURES];
} Tr10Edge;
typedef struct {
    unsigned nodes, edges;
    uint32_t reserve_kj, reserve_cm;
    Tr10Node node[TR10_NODES];
    Tr10Edge edge[TR10_EDGES];
} Tr10Plan;
typedef struct {
    Tr10Reason reason;
    unsigned node, failure, edge, evaluated;
} Tr10Report;

/* Columns 0..5 represent separate, persistent single failures. All
   nonterminal nodes are possible entry points. See TRANSITION.md. */
#ifdef __cplusplus
extern "C" {
#endif
bool tr10_evaluate(const Tr10Plan *plan,Tr10Report *report);
bool tr10_permit_demo_transition(void);
#ifdef __cplusplus
}
#endif
#endif
