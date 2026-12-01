#include "solvers.h"
#include <float.h>
#include <math.h>

static int reachability(const IKInput *in, float *n) {
    /* Invalid: a length that is not a positive finite number, or a non-finite
     * |u|^2 (NaN/inf target, or float32 overflow). Same rule as the root C. */
    if (!(in->upper > 0 && in->lower > 0)) return 1; /* also rejects NaN */
    *n = in->x * in->x + in->y * in->y;
    /* With both lengths > 0, upper + lower + n is finite exactly when all
     * three are: one check for inf lengths and NaN/inf/overflowing n. */
    float sum = in->upper + in->lower;
    if (!(sum + *n <= FLT_MAX)) return 1;
    if (*n == 0) return 2;
    if (*n > sum * sum) return 3;
    float difference = in->upper - in->lower;
    if (*n < difference * difference) return 4;
    return 0;
}

IKResult ik_circles(const IKInput *in) {
    float n;
    IKResult out = {0};
    out.status = reachability(in, &n);
    if (out.status) return out;
    /* a = x/d and h = y/d scale the target vector directly, so d = sqrt(n)
     * is never needed: one divide and one sqrt instead of two of each. */
    float inv_n = 1.0f / n;
    /* (r - R)(r + R): exact cancellation when the lengths are close. */
    float a = ((in->upper - in->lower) * (in->upper + in->lower) + n) * inv_n * 0.5f;
    float h = sqrtf(fmaxf(0, in->upper * in->upper * inv_n - a * a)) * in->orientation;
    out.x = a * in->x - h * in->y;
    out.y = a * in->y + h * in->x;
    return out;
}

IKResult ik_cosines(const IKInput *in) {
    float n;
    IKResult out = {0};
    out.status = reachability(in, &n);
    if (out.status) return out;
    float d = sqrtf(n);
    float ratio = ((in->upper - in->lower) * (in->upper + in->lower) + n) / (2.0f * in->upper * d);
    float theta = acosf(fminf(1, fmaxf(-1, ratio)));
    float angle = atan2f(in->y, in->x) + theta * in->orientation;
    out.x = cosf(angle) * in->upper;
    out.y = sinf(angle) * in->upper;
    return out;
}
