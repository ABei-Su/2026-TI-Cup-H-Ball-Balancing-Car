#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#include <stdint.h>

static inline int32_t clamp_i32(int32_t value, int32_t minimum, int32_t maximum)
{
    return (value < minimum) ? minimum : ((value > maximum) ? maximum : value);
}

static inline int32_t abs_i32(int32_t value)
{
    return (value < 0) ? -value : value;
}

#endif
