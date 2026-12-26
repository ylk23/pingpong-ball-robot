#include "range.h"

/* openmv_v2/detector.py range_mm, exact tilted-plane projection. */
float range_mm(uint16_t cy) {
    float u = (float)cy - 120.0f;
    float num = (500.0f - 20.0f) * (295.0f - u * 0.3612055f);
    float den = u + 295.0f * 0.3612055f;
    return num <= 0 || den <= 0.5f ? -1.0f : num / den;
}

/* encoder_distance_test_main.c: 80 mm wheel, 4000 quadrature counts. */
int32_t mean_x_mm(int32_t lf, int32_t rf) {
    return (int32_t)(((int64_t)lf + rf) * 251327L / (4000L * 2000L));
}
