/*
 * VL53L0X API platform: basic types.
 * The API wants the fixed-width integer types and FixPoint1616_t.
 */
#ifndef VL53L0X_TYPES_H_
#define VL53L0X_TYPES_H_

#include <stddef.h>
#include <stdint.h>

/* 16.16 fixed point, used by the API for rates (MCPS) and sigma (mm) */
typedef uint32_t FixPoint1616_t;

#endif /* VL53L0X_TYPES_H_ */
