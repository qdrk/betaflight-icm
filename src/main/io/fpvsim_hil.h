#pragma once

#include <stdbool.h>
#include <stdint.h>

// Both reports use ID zero (unnumbered) and little-endian fields.
// OUT: version, active, sequence, three signed body rates in 1/8 degree/s.
// IN: version, armed, echoed sequence, four logical QUADX DShot values.
enum { HIL_VERSION = 0xb1, HIL_OUT_BYTES = 10, HIL_IN_BYTES = 12 };
// Zero while ready. Otherwise a HIL-specific Blackbox disarm reason.
uint8_t hilArmingBlock(bool armSwitchOff);
void hilReadGyro(float rates[3]);
void hilCaptureMotors(const float *values, unsigned count);
void hilUsbReceive(const uint8_t request[HIL_OUT_BYTES]);
void hilGyroFiltered(void);
// Called with USB interrupts masked; storage remains valid until IN completes.
bool hilUsbSendMotors(uint16_t sequence, bool armed, const uint16_t motors[4]);
void hilUsbReset(void);
