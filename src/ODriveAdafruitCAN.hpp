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
    const uint32_t packetId = id & 0x1FFFFFFFu;     // 29-bit mask
    const bool rtr = !data;

    if (isExtended) {
        can_intf.beginExtendedPacket((long)packetId, (int)length, rtr);
    } else {
        can_intf.beginPacket((int)packetId, (int)length, rtr);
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

        // Read packet id as 29-bit identifier
        msg.id = intf.packetId() & 0x1FFFFFFFu;

        // Re-apply ODriveArduino convention: MSB indicates extended.
        if (intf.packetExtended()) {
            msg.id = msg.id | 0x80000000u;
        } else {
            msg.id = msg.id;
        }

        // Set length from packet size
        msg.len = (uint8_t) packetSize;
        if (msg.len > 8) msg.len = 8;

        // Read data into buffer
        for (uint8_t i = 0; i < msg.len && intf.available(); i++)
            msg.buffer[i] = (uint8_t)intf.read();

        onCanMessage(msg);
    }
}

// Create the wrapper the same way as other adapters
CREATE_CAN_INTF_WRAPPER(CANControllerClass)
