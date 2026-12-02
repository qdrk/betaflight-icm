/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>

#include "platform.h"
#ifdef FPVSIM_HIL
#include "io/fpvsim_hil.h"
#endif

#ifdef USE_USB_CDC_HID

#include "common/maths.h"
#include "fc/rc_controls.h"
#include "rx/rx.h"
#include "pg/usb.h"
#include "sensors/battery.h"
#include "usb_cdc_hid.h"

#define USB_CDC_HID_NUM_AXES 8
#define USB_CDC_HID_NUM_BUTTONS 8

#define USB_CDC_HID_RANGE_MIN -127
#define USB_CDC_HID_RANGE_MAX 127

// In the windows joystick driver, the axes are defined as shown in the second column.

const uint8_t hidChannelMapping[] = {
    ROLL,     // X
    PITCH,    // Y
    AUX3,     // Z
    YAW,      // X Rotation
    AUX1,     // Z Rotation
    THROTTLE, // Y Rotation
    AUX4,     // Slider
    AUX2,     // Dial
    AUX5,     // Button 1
    AUX6,     // Button 2
    AUX7,     // Button 3
    AUX8,     // Button 4
    AUX9,     // Button 5
    AUX10,    // Button 6
    AUX11,    // Button 7
    AUX12     // Button 8
};

static int8_t hidAxisValue(uint8_t channel)
{
    return (int)scaleRangef(constrainf(rcGetChannel(channel), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX, 0, USB_CDC_HID_RANGE_MAX - USB_CDC_HID_RANGE_MIN) + USB_CDC_HID_RANGE_MIN;
}

void sendRcDataToHid(void)
{
    int8_t report[9];
     // Axes
    for (unsigned i = 0; i < USB_CDC_HID_NUM_AXES; i++) {
        const uint8_t channel = hidChannelMapping[i];
        report[i] = hidAxisValue(channel);
        if (channel == PITCH) {
            // PITCH is inverted in Windows
            report[i] = -report[i];
        }
    }

    // Buttons
    // Each bit in one byte represents one button so we have 8 buttons in one-byte-data
    report[8] = 0;
    for (unsigned i = 0; i < USB_CDC_HID_NUM_BUTTONS; i++) {
        const uint8_t channel = hidChannelMapping[i + USB_CDC_HID_NUM_AXES];
        if (hidAxisValue(channel) > 0) {
            report[8] |= (1 << i);
        }
    }

    sendReport((uint8_t*)report, sizeof(report));
}

#ifdef FPVSIM_HIL
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/core.h"
#include "fc/runtime_config.h"

static volatile timeMs_t sampleTimeMs;
static volatile bool streaming;
static volatile uint8_t armBlock = DISARM_REASON_HIL_USB_RESET;
static volatile int16_t sampleRates[3];
// A newer USB request supersedes any reply that has not gone on the wire.
typedef enum { HIL_IDLE, HIL_WAIT_GYRO, HIL_WAIT_FILTER, HIL_WAIT_MIX } hilReplyStage_e;
static volatile hilReplyStage_e replyStage;
static volatile uint16_t requestSequence;
static volatile uint32_t requestCycles;
static uint8_t mixesLeft;
// Give the normal filter three PID updates, with a bound for slower PID loops.
#define HIL_MAX_MIX_WAIT_US 300U

// Call from the USB IRQ or with IRQs masked, so the timestamp and streaming
// flag belong to the same report. millis() reads one monotonic counter in
// both contexts, including when the SysTick interrupt is pending.
static bool freshAt(timeMs_t now)
{
    return streaming && (timeMs_t)(now - sampleTimeMs) < 100U;
}

static void blockUntilArmCycle(uint8_t reason)
{
    if (!armBlock) {
        armBlock = reason;
    }
}

uint8_t hilArmingBlock(bool armSwitchOff)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!freshAt(millis())) {
        blockUntilArmCycle(DISARM_REASON_HIL_TIMEOUT);
    } else if (armSwitchOff) {
        armBlock = 0;
    }
    const uint8_t reason = armBlock;
    __set_PRIMASK(mask);
    return reason;
}

void hilUsbReset(void)
{
    blockUntilArmCycle(DISARM_REASON_HIL_USB_RESET);
    streaming = false;
    replyStage = HIL_IDLE;
}

void hilReadGyro(float rates[3])
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool fresh = freshAt(millis());
    for (unsigned axis = 0; axis < 3; ++axis) {
        rates[axis] = fresh ? sampleRates[axis] * 0.125f : 0.0f;
    }
    if (replyStage == HIL_WAIT_GYRO) {
        replyStage = HIL_WAIT_FILTER;
    }
    __set_PRIMASK(mask);
}

void hilGyroFiltered(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (replyStage == HIL_WAIT_FILTER) {
        mixesLeft = 3;
        replyStage = HIL_WAIT_MIX;
    }
    __set_PRIMASK(mask);
}

void hilCaptureMotors(const float *values, unsigned count)
{
    if (replyStage != HIL_WAIT_MIX) {
        return;
    }
    uint16_t next[4] = {0};
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    // A USB IRQ may have replaced this sample while the flight task was running.
    if (replyStage == HIL_WAIT_MIX) {
        if (mixesLeft > 1 && (uint32_t)(getCycleCounter() - requestCycles) < clockMicrosToCycles(HIL_MAX_MIX_WAIT_US)) {
            --mixesLeft;
            __set_PRIMASK(mask);
            return;
        }
        const bool armed = count == 4 && freshAt(millis()) && !armBlock && ARMING_FLAG(ARMED);
        if (armed) {
            for (unsigned i = 0; i < 4; ++i) {
                const float value = values[i];
                next[i] = value >= 48 && value <= 2047 ? (uint16_t)(value + 0.5f) : 0;
            }
        }
        if (hilUsbSendMotors(requestSequence, armed, next)) {
            replyStage = HIL_IDLE;
        }
    }
    __set_PRIMASK(mask);
}

void hilUsbReceive(const uint8_t request[HIL_OUT_BYTES])
{
    const timeMs_t now = millis();
    const bool continuous = freshAt(now);
    streaming = request[0] == HIL_VERSION && request[1] == 1;
    for (unsigned i = 0; i < 3; ++i) {
        sampleRates[i] = (int16_t)(request[4 + i * 2] | request[5 + i * 2] << 8);
    }
    sampleTimeMs = now;
    if (!streaming) {
        blockUntilArmCycle(DISARM_REASON_HIL_INACTIVE);
    } else if (!continuous) {
        blockUntilArmCycle(DISARM_REASON_HIL_TIMEOUT);
    }
    requestCycles = getCycleCounter();
    requestSequence = request[2] | ((uint16_t)request[3] << 8);
    replyStage = streaming ? HIL_WAIT_GYRO : HIL_IDLE;
    if (!streaming) {
        const uint16_t stopped[4] = {0};
        hilUsbSendMotors(requestSequence, false, stopped);
    }
}
#endif

bool cdcDeviceIsMayBeActive(void)
{
    return usbDevConfig()->type == COMPOSITE && usbIsConnected() && (getBatteryState() == BATTERY_NOT_PRESENT || batteryConfig()->voltageMeterSource == VOLTAGE_METER_NONE);
}
#endif
