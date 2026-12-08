/* Host-only NEON lane semantics for exercising conditional source paths.
 * This does not check ARM instruction generation, FMA rounding or performance.
 */
#ifndef WEIGHTED_NEON_EMULATION_TEST
#error "This header is only for Weighted Mapping host regression tests"
#endif
#ifndef TEST_ARM_NEON_H
#define TEST_ARM_NEON_H
#include <stdint.h>
#include <string.h>
#include <math.h>
typedef float float32x4_t __attribute__((vector_size(16)));
typedef uint16_t uint16x4_t __attribute__((vector_size(8)));
typedef uint16_t uint16x8_t __attribute__((vector_size(16)));
typedef uint32_t uint32x2_t __attribute__((vector_size(8)));
typedef uint32_t uint32x4_t __attribute__((vector_size(16)));

#define TEST_DUP(name, type, scalar, n) \
static inline type name(scalar x) { type r; for(int i=0;i<n;i++) r[i]=x; return r; }
TEST_DUP(vdup_n_u16, uint16x4_t, uint16_t, 4)
TEST_DUP(vdupq_n_u16, uint16x8_t, uint16_t, 8)
TEST_DUP(vdupq_n_f32, float32x4_t, float, 4)
#define TEST_MINMAX(name, type, n, op) \
static inline type name(type a,type b) { type r; for(int i=0;i<n;i++) r[i]=a[i] op b[i]?a[i]:b[i]; return r; }
TEST_MINMAX(vmin_u16, uint16x4_t, 4, <)
TEST_MINMAX(vminq_u16, uint16x8_t, 8, <)
TEST_MINMAX(vminq_f32, float32x4_t, 4, <)
TEST_MINMAX(vmaxq_f32, float32x4_t, 4, >)

static inline uint16x4_t vld1_u16(const uint16_t *p) { uint16x4_t r; memcpy(&r,p,sizeof(r)); return r; }
static inline float32x4_t vld1q_f32(const float *p) { float32x4_t r; memcpy(&r,p,sizeof(r)); return r; }
static inline void vst1q_f32(float *p,float32x4_t r) { memcpy(p,&r,sizeof(r)); }
static inline uint16x8_t vld1q_u16(const uint16_t *p) { uint16x8_t r; memcpy(&r,p,sizeof(r)); return r; }
static inline void vst1_u16(uint16_t *p,uint16x4_t r) { memcpy(p,&r,sizeof(r)); }
static inline uint16_t vget_lane_u16(uint16x4_t a,int i) { return a[i]; }
static inline uint32_t vget_lane_u32(uint32x2_t a,int i) { return a[i]; }
static inline uint16x4_t vset_lane_u16(uint16_t x,uint16x4_t a,int i) { a[i]=x; return a; }
static inline uint16x4_t vget_low_u16(uint16x8_t a) { return (uint16x4_t){a[0],a[1],a[2],a[3]}; }
static inline uint16x4_t vget_high_u16(uint16x8_t a) { return (uint16x4_t){a[4],a[5],a[6],a[7]}; }
static inline uint32x2_t vget_low_u32(uint32x4_t a) { return (uint32x2_t){a[0],a[1]}; }
static inline uint32x2_t vget_high_u32(uint32x4_t a) { return (uint32x2_t){a[2],a[3]}; }
static inline uint32x4_t vmovl_u16(uint16x4_t a) { return (uint32x4_t){a[0],a[1],a[2],a[3]}; }
static inline uint16x4_t vmovn_u32(uint32x4_t a) { return (uint16x4_t){a[0],a[1],a[2],a[3]}; }
static inline float32x4_t vcvtq_f32_u32(uint32x4_t a) { return (float32x4_t){a[0],a[1],a[2],a[3]}; }
static inline uint32x4_t vcvtq_u32_f32(float32x4_t a) { return (uint32x4_t){a[0],a[1],a[2],a[3]}; }
static inline uint16x8_t vaddq_u16(uint16x8_t a,uint16x8_t b) { return a+b; }
static inline float32x4_t vaddq_f32(float32x4_t a,float32x4_t b) { return a+b; }
static inline float32x4_t vsubq_f32(float32x4_t a,float32x4_t b) { return a-b; }
static inline float32x4_t vmulq_f32(float32x4_t a,float32x4_t b) { return a*b; }
static inline float32x4_t vnegq_f32(float32x4_t a) { return -a; }
static inline float32x4_t vrecpeq_f32(float32x4_t a) {
    float32x4_t r;
    for (int i=0;i<4;i++) {
        int e;
        float m=frexpf(1.0f/a[i],&e);
        r[i]=ldexpf(floorf(m*512.0f+0.5f)/512.0f,e);
    }
    return r;
}
static inline float32x4_t vrecpsq_f32(float32x4_t a,float32x4_t b) { return 2.0f-a*b; }
static inline float32x4_t vmulq_n_f32(float32x4_t a,float b) { return a*b; }
static inline float32x4_t vmlaq_f32(float32x4_t a,float32x4_t b,float32x4_t c) { return a+b*c; }
static inline uint32x4_t vmull_u16(uint16x4_t a,uint16x4_t b) { return vmovl_u16(a)*vmovl_u16(b); }
static inline uint32x4_t vmlal_u16(uint32x4_t a,uint16x4_t b,uint16x4_t c) { return a+vmull_u16(b,c); }
static inline uint32x2_t vpadd_u32(uint32x2_t a,uint32x2_t b) { return (uint32x2_t){a[0]+a[1],b[0]+b[1]}; }
static inline uint32x4_t vpaddlq_u16(uint16x8_t a) { return (uint32x4_t){a[0]+a[1],a[2]+a[3],a[4]+a[5],a[6]+a[7]}; }
#endif
