/* T6 V0.8. Offline laboratory only. No physical actuation port. */
#ifndef T6_FRAME_H
#define T6_FRAME_H
#include <stdint.h>
#include <stdbool.h>
#ifdef _WIN32
#define PORT __declspec(dllexport)
#else
#define PORT
#endif
enum {T6_OK, T6_INPUT, T6_SEQUENCE, T6_EPOCH, T6_BOUNDS, T6_SOLVER, T6_MONITOR};
typedef struct {
    uint32_t seq, stamp_us, now_us, epoch, isolated, valid;
    double xyz[3], vel[3], rpy[3], rates[3], sn, cs; /* NED, radians, sin/cos yaw */
    double cap[6]; /* N, before isolation */
} Snapshot8;
typedef struct {
    uint32_t next, epoch, isolated, profile;
    double x,y, prior[6];
} State8;
typedef struct {
    uint32_t seq,epoch,isolated,iterations,unmet,status;
    double demand[4], proposal[6], residual[4];
} Report8;
typedef struct { double lo[6],hi[6]; } Bounds8;
#ifdef __cplusplus
extern "C" {
#endif
PORT int t6_triplex(State8 *,const Snapshot8 [3],Report8 [3]);
PORT int t6_nav_select(State8 *,const Snapshot8 [3],Report8 [3]);
PORT int t6_frame(State8 *,const Snapshot8 *,Report8 *);
PORT int t6_allocate(double,double,const double[4],const double[6],const Bounds8 *,double[6]);
bool limits8(const State8 *,const Snapshot8 *,Bounds8 *);
void law8(const State8 *,const Snapshot8 *,double[4]);
bool check8(const State8 *,const Snapshot8 *,Report8 *);
#ifdef __cplusplus
}
#endif

static inline bool inside8(double z,double a,double b){return z>=a && z<=b;}
static inline double clip8(double v,double a,double b){return v<a?a:v>b?b:v;}
#endif

