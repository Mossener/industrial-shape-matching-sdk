#include "industrial_shape_native.h"

int main(void) {
    const uint8_t scene[9] = {0};
    const uint8_t weights[180] = {100};
    const int32_t point[1] = {0};
    const int32_t hit[1] = {1};
    int32_t output[3] = {-9, -9, -9};
    int kept = cvp_vendor_local_topk_v1(scene, 9, 3, 3, weights, 180,
        point, point, point, 1, hit, hit, 1, 1, 0, 2, 0, 2, output, 3);
    return kept == 1 && output[0] == 100 && output[1] == 0 && output[2] == 0 ? 0 : 1;
}
