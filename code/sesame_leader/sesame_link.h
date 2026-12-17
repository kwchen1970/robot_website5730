/*
 * Leader -> follower link over BLE advertising. Keep this file identical in
 * sesame_leader/ and sesame_follower/.
 *
 * The leader broadcasts its current move about ten times a second as
 * manufacturer-specific advertising data. No connection or pairing is
 * needed. The follower reads the move, plus the signal strength (RSSI) of
 * each packet, which it uses as a rough "how close is the leader" reading.
 *
 * Manufacturer data payload (after the 0xFF AD type):
 *   [0..1] company ID 0xFFFF (reserved for testing), little endian
 *   [2..3] 'S' 'Z' magic
 *   [4]    format version
 *   [5]    move (link_move_t)
 *   [6]    flags (bit 0: dab face on)
 *   [7]    gait phase delay in units of 10 ms
 */
#ifndef SESAME_LINK_H
#define SESAME_LINK_H

#include <stdbool.h>
#include <stdint.h>

// ################## BEGIN AI-GENERATED CODE ##################
#define LINK_VERSION 1u

typedef enum {
    LINK_HOLD,      // stopped: freeze the current pose
    LINK_STAND,
    LINK_LIE,
    LINK_DANCE,
    LINK_FORWARD,
    LINK_BACKWARD,
    LINK_LEFT,
    LINK_RIGHT,
    LINK_SLAP,      // the leader's wake-up gesture
    LINK_SCISSOR,
    LINK_DRAGWALK,
    LINK_SNOWANGEL,
    LINK_CRABRAVE,
    LINK_SLEEP,     // follower-only sleep request; leader motion is unchanged
    LINK_MOVE_COUNT
} link_move_t;

static const char *const link_move_names[LINK_MOVE_COUNT] = {
    "hold", "stand", "lie", "dance", "forward", "backward", "left", "right", "slap",
    "scissor", "dragwalk", "snowangel", "crabrave", "sleep"
};

typedef struct {
    link_move_t move;
    bool dab;
    unsigned frame_ms;
} link_packet_t;

// Flags AD (3 bytes) + manufacturer AD (2 + 8 bytes).
#define LINK_ADV_LEN 13u
// ################## END AI-GENERATED CODE ##################

// ################## BEGIN AI-GENERATED CODE ##################
static inline void link_encode(uint8_t out[LINK_ADV_LEN], const link_packet_t *p) {
    unsigned frame = p->frame_ms / 10u;
    if (frame > 255u) frame = 255u;
    const uint8_t adv[LINK_ADV_LEN] = {
        0x02, 0x01, 0x06,                // flags: LE general discoverable, no BR/EDR
        0x09, 0xFF, 0xFF, 0xFF, 'S', 'Z',
        LINK_VERSION, (uint8_t)p->move, (uint8_t)(p->dab ? 1u : 0u), (uint8_t)frame,
    };
    for (unsigned i = 0; i < LINK_ADV_LEN; ++i) out[i] = adv[i];
}



// Walks the advertising data looking for a Sesame leader payload.
// Returns false for anything else (phones, headphones, other formats).


static inline bool link_decode(const uint8_t *data, unsigned len, link_packet_t *out) {
    unsigned i = 0;
    while (i < len) {
        unsigned field = data[i];
        if (field == 0 || i + 1 + field > len) return false;
        const uint8_t *v = &data[i + 1];
        if (field == 9 && v[0] == 0xFF && v[1] == 0xFF && v[2] == 0xFF &&
            v[3] == 'S' && v[4] == 'Z' && v[5] == LINK_VERSION &&
            v[6] < LINK_MOVE_COUNT) {
            out->move = (link_move_t)v[6];
            out->dab = v[7] & 1u;
            out->frame_ms = v[8] * 10u;
            return true;
        }
        i += 1 + field;
    }
    return false;
}
// ################## END AI-GENERATED CODE ##################


#endif
