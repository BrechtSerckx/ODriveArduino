// CAN glue layer for Adafruit_CAN platforms.
// Matches the ODriveArduino "hardware CAN" adapter style.
// See ODriveHardwareCAN.hpp for documentation.

#pragma once

#include "ODriveCAN.h"

// Adafruit_CAN provides CANControllerClass API.
#include <CANController.h>   // defines CANControllerClass

// Convenience message type (Adafruit_CAN doesn't define a public "message" struct).
struct CanMsg {
    uint32_t id;        // MSB indicates extended (0x80000000) per ODriveArduino convention
    uint8_t  len;
    uint8_t  buffer[8];
};

// Must be defined by the application if you want to use defaultCanReceiveCallback().
void onCanMessage(const CanMsg& msg);

// -----------------------------
// TX
// -----------------------------
// MSB of id means "extended"
// if data is null, it's a remote request frame (RTR)
static bool sendMsg(CANControllerClass& can_intf, uint32_t id, uint8_t length, const uint8_t* data) {
    const bool isExtended = (id & 0x80000000u) != 0;
    const uint32_t arb_id = id & 0x1FFFFFFFu;     // 29-bit mask
    const bool rtr = !data;

    if (isExtended) {
        can_intf.beginExtendedPacket((long)arb_id, (int)length, rtr);
    } else {
        can_intf.beginPacket((int)arb_id, (int)length, rtr);
    }

    if (data) {
        // write() returns size_t, but we just want best-effort.
        can_intf.write(data, length);
    }
    return can_intf.endPacket() > 0;
}

// -----------------------------
// RX → ODriveCAN dispatcher
// -----------------------------
static void onReceive(const CanMsg& msg, ODriveCAN& odrive) {
    odrive.onReceive(msg.id, msg.len, msg.buffer);
}

// -----------------------------
// RX pump (polling-friendly)
// -----------------------------

// Drain ALL currently queued packets from the controller.
// max_events prevents infinite loops on high bus load.
static void pumpEvents(CANControllerClass& intf, int max_events = 100) {
    while (max_events-- > 0) {
        int packetSize = intf.parsePacket();
        if (!packetSize) {
            break; // no more queued frames
        }

        CanMsg msg{};
        const uint32_t arb_id = (uint32_t)intf.packetId() & 0x1FFFFFFFu;

        // Re-apply ODriveArduino convention: MSB indicates extended.
        if (intf.packetExtended()) {
            msg.id = arb_id | 0x80000000u;
        } else {
            msg.id = arb_id;
        }

        msg.len = (uint8_t) packetSize;
        if (msg.len > 8) msg.len = 8;

        for (uint8_t i = 0; i < msg.len && intf.available(); i++) {
            int b = intf.read();
            msg.buffer[i] = (b < 0) ? 0 : (uint8_t)b;
        }

        onCanMessage(msg);
    }
}

// Create the wrapper the same way as other adapters
CREATE_CAN_INTF_WRAPPER(CANControllerClass)
