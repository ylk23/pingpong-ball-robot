#include "range.h"

/* openmv_v2/detector.py range_mm, exact tilted-plane projection. */
float range_mm(uint16_t cy) {
    float u = (float)cy - 120.0f;
    float num = (500.0f - 20.0f) * (295.0f - u * 0.3612055f);
    float den = u + 295.0f * 0.3612055f;
    return num <= 0 || den <= 0.5f ? -1.0f : num / den;
}

/* 80 mm wheel, 4000 quadrature counts/rev.
 * Includes single-encoder fallback if one channel wire is loose (|a|>80 && |b|<10). */
int32_t mean_x_mm(int32_t lf, int32_t rf) {
    int32_t alf = lf < 0 ? -lf : lf;
    int32_t arf = rf < 0 ? -rf : rf;
    int64_t sum;
    if (alf > 80 && arf < 10) {
        sum = 2LL * (int64_t)lf;
    } else if (arf > 80 && alf < 10) {
        sum = 2LL * (int64_t)rf;
    } else {
        sum = (int64_t)lf + (int64_t)rf;
    }
    return (int32_t)(sum * 251327LL / (4000LL * 2000LL));
}
