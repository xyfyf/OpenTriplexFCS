/* SPDX-License-Identifier: GPL-3.0-or-later
 * Fixed QR norm for the bounded allocator inputs, plus optional host
 * replay arithmetic. The trigonometric routines are host experiments. */
#ifndef REPLAY_MATH11_H
#define REPLAY_MATH11_H
#include <math.h>
#include <float.h>

/* The last rotations of an underdetermined allocation can amplify the
 * difference between two platform implementations of hypot. Use a single
 * sequence here, including ordinary SIL builds. Scaling avoids squaring
 * large entries. The caller checks the result before using it as a divisor. */
static inline double rm11_rotation_norm(double a,double b)
{
    if(!isfinite(a)||!isfinite(b))return NAN;
    double x=fabs(a),y=fabs(b);
    double hi=x>y?x:y,lo=x>y?y:x;
    if(hi==0.)return 0.;
    double r=lo/hi;
    return hi*sqrt(1.+r*r);
}

#if defined(OTF11_REPLAY_MATH)
#if defined(P11_EXTERNAL)
#error OTF11_REPLAY_HOST_ONLY
#endif
#if defined(__FAST_MATH__)
#error Replay requires strict floating-point evaluation
#endif
_Static_assert(FLT_RADIX == 2 && DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024 &&
               FLT_EVAL_METHOD == 0, "replay requires direct binary64 evaluation");

#define rm11_hypot rm11_rotation_norm

/* The SIL inputs to sin/cos are bounded orientations and one gust cycle.
 * Reduce to [-pi/4,pi/4] in two terms. The integer is deliberately bounded.
 * Degree 19/18 Maclaurin polynomials are evaluated without contraction. */
static inline double rm11_circular(double a,int cosine)
{
    if(!(fabs(a)<=8.))return NAN;
    if(a==0.)return cosine?1.:a;
    int n=(int)round(a*0.63661977236758134308);
    double x=(a-(double)n*0x1.921fb54442d18p0)-(double)n*6.1232339957367658861e-17;
    /* The nearest binary64 half-pi constant multiplied by n is exact here.
     * Its low significand bits are zero for this small integer range. */
    int quadrant=(n+cosine+8)%4;
    double z=-x*x;
    double v;
    if(quadrant&1){
        v=1./6402373705728000.;
        v=1./20922789888000.+z*v;
        v=1./87178291200.+z*v;
        v=1./479001600.+z*v;
        v=1./3628800.+z*v;
        v=1./40320.+z*v;
        v=1./720.+z*v;
        v=1./24.+z*v;
        v=1./2.+z*v;
        v=1.+z*v;
    }else{
        v=1./121645100408832000.;
        v=1./355687428096000.+z*v;
        v=1./1307674368000.+z*v;
        v=1./6227020800.+z*v;
        v=1./39916800.+z*v;
        v=1./362880.+z*v;
        v=1./5040.+z*v;
        v=1./120.+z*v;
        v=1./6.+z*v;
        v=x+(x*z)*v;
    }
    return quadrant>=2?-v:v;
}
static inline double rm11_sin(double x){return rm11_circular(x,0);}
static inline double rm11_cos(double x){return rm11_circular(x,1);}
static inline double rm11_tan(double x)
{
    /* Only needed for small commanded pitch in this experiment. */
    if(!(fabs(x)<=1.))return NAN;
    return rm11_sin(x)/rm11_cos(x);
}
static inline double rm11_atan2(double y,double x)
{
    if(!isfinite(x)||!isfinite(y))return NAN;
    const double half_pi=0x1.921fb54442d18p0;
    if(y==0.)return copysign(signbit(x)?2.*half_pi:0.,y);
    if(x==0.)return copysign(half_pi,y);
    double ax=fabs(x),ay=fabs(y);
    double r=ay>ax?ax/ay:ay/ax;
    /* Rotate the octant if needed, then halve the angle. |u| <= tan(pi/16).
     * The omitted term before doubling is bounded by |u|^27 / 27. */
    int rotate=r>0.41421356237309504880;
    if(rotate)r=(r-1.)/(r+1.);
    double u=r/(1.+sqrt(1.+r*r)),z=-u*u;
    double f=1./25.;
    for(int i=23;i>=3;i-=2)f=1./(double)i+z*f;
    double t=2.*(u+(u*z)*f);
    if(rotate)t=.5*half_pi+t;
    if(ay>ax)t=half_pi-t;
    if(x<0.)t=2.*half_pi-t;
    return copysign(t,y);
}
static inline double rm11_asin(double x)
{
    if(!(fabs(x)<=1.))return NAN;
    return rm11_atan2(x,sqrt((1.-x)*(1.+x)));
}
#else
#define rm11_sin sin
#define rm11_cos cos
#define rm11_tan tan
#define rm11_atan2 atan2
#define rm11_asin asin
#define rm11_hypot hypot
#endif
#endif
