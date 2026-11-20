#ifndef VEHICLE_H
#define VEHICLE_H

#include "driver/motor.h"

/* Omni-wheel geometry in metres: the four wheels sit on a rectangle around the
 * body, LX is the lateral half-distance and LY the longitudinal one. These are
 * measured on the car, not derived, so they are the first thing to re-check
 * after a frame change. */
#define WHEEL_RADIUS 0.045f  // m
#define LX 0.13571f          // 轮心到中心横向距离 (m)
#define LY 0.1590f           // 轮心到中心纵向距离 (m)

/**
 * Turns a normalized body command into the four wheel targets.
 *
 * vx/vy/omega arrive in -1..1 and are scaled onto the wheel speed limit before
 * the omni-wheel kinematics run. When one wheel would exceed that limit the
 * four targets are scaled together, so the commanded direction of travel never
 * changes. Each target goes to the motor id the wheel table in vehicle.c
 * gives it; the motors close their own loop from there.
 */
void Vehicle_SetVelocity(float vx_n, float vy_n, float wz_n);

#endif /* VEHICLE_H */
