#ifndef ARM_PORT_H
#define ARM_PORT_H

#include "motion/arm.h"

/*
 * Adapter from the arm model to the servo bank.
 *
 * The binding ("joint N is driven by this servo id") lives in arm_port.c as one
 * row per joint, exactly like the gimbal's two-row mapping. The servo rows
 * themselves are still unbound, so a write is a no-op until the linkage is
 * wired - the protocol, the model and the state machine do not change then.
 */
void ArmPort_Write(const int16_t angles[ARM_JOINT_COUNT]);

#endif /* ARM_PORT_H */
