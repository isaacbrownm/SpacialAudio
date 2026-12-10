/* Just enough of libm for a freestanding wasm32 build; the page supplies these from JS Math. */
#pragma once
float sinf(float), cosf(float), expf(float), powf(float, float), asinf(float);
#define sqrtf(x) __builtin_sqrtf(x)
#define sqrt(x)  __builtin_sqrt(x)
#define fabsf(x) __builtin_fabsf(x)
