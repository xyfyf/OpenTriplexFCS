#ifndef T6_PROFILE_H
#define T6_PROFILE_H
/* Distinct builds prohibit mixing controller mass and simulation profile. */
#ifdef T6_LEGACY
#define MODEL_ID 604u
#define MASS_KG 2500.0f
#define WEIGHT_N 24516.625f
#else
#define MODEL_ID 610u
#define MASS_KG 2177.243376f
#define WEIGHT_N 21351.46375325f
#endif
#endif
