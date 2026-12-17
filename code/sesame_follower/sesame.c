/*
 * Sesame eight-servo manual control and supplied Sesame gait: Pico 2 W + Xbox Bluetooth control.
 * Connect using USB serial (115200 baud, newline or CR line ending).
 *
 * Proposed wiring -- GP numbers are GPIO numbers, NOT header pin numbers.
 * Diagram ID  Label  Joint shown in supplied schematic   GPIO  Header pin
 *     00       R1    right upper/body joint              GP2      4
 *     01       R2    right lower/body joint              GP3      5
 *     02       L1    left upper/body joint               GP4      6
 *     03       L2    left lower/body joint               GP5      7
 *     04       R4    right lower/outer leg joint         GP6      9
 *     05       R3    right upper/outer leg joint         GP7     10
 *     06       L3    left upper/outer leg joint          GP8     11
 *     07       L4    left lower/outer leg joint          GP9     12
 * "Upper/lower" means position in the image, not an assumed front/back.
 * The schematic numbers 00..07 identify servos; they are NOT GPIO numbers.
 *
 * Wire each servo SIGNAL to its GPIO. Use a separate servo-rated supply
 * at the voltage specified for your servos, with its ground connected to
 * Pico GND (e.g. header pin 3). Do not power eight servos from Pico 3V3.
 * Support the robot and test one joint at a time before fitting linkages.
 *
 * 50 Hz PWM = one pulse every 20 ms. Pulse WIDTH sets servo position.
 * The demo's 1 kHz PWM is not the usual hobby-servo control signal.
 * Default 500..2500 us limits give MG90S-style servos their full ~180
 * degrees with 90 at 1500 us. Units vary: if one strains or buzzes at an
 * end, narrow that servo's limits below (e.g. 600..2400).
 * "Degrees" below are nominal electrical commands, not calibrated leg angles.
 * The schematic's mirrored directions require mechanical calibration later.
 * No PWM pulses at boot. A first position command may move a joint suddenly.
 * 'off' stops pulses; it does not disconnect servo power or guarantee release.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"
#include "pico/cyw43_arch.h"
#if PICO_RP2350
#include "hardware/structs/powman.h"
#endif
#include <btstack.h>
#include <uni.h>
#include "oled_face.h"
#include "sesame_link.h"

#define SERVO_COUNT 8
#define FRAME_US 20000u

typedef struct {
    const char *name;
    uint gpio;
    uint min_us;     // Edit individually after checking servo/linkage limits.
    uint max_us;
    uint pulse_us;   // Zero means pulses are off.
} servo_t;

// Array order is exactly the diagram's 00..07 numbering.
static servo_t servos[SERVO_COUNT] = {
    {"R1", 2, 500, 2500, 0}, // 00: right upper body
    {"R2", 3, 500, 2500, 0}, // 01: right lower body
    {"L1", 4, 500, 2500, 0}, // 02: left upper body
    {"L2", 5, 500, 2500, 0}, // 03: left lower body
    {"R4", 6, 500, 2500, 0}, // 04: right lower outer leg
    {"R3", 7, 500, 2500, 0}, // 05: right upper outer leg
    {"L3", 8, 500, 2500, 0}, // 06: left upper outer leg
    {"L4", 9, 500, 2500, 0}, // 07: left lower outer leg
};

// Stagger first PWM activation, including re-enabling after OFF. This reduces
// simultaneous commanded movement; it cannot switch or sequence servo power.
#define SERVO_START_GAP_MS 150u
static uint pending_pulse[SERVO_COUNT];
static uint32_t last_servo_start;
static bool servo_started;


static void write_pulse(servo_t *servo, uint us) {
    servo->pulse_us = us;
    pwm_set_gpio_level(servo->gpio, us);
}


static void set_pulse(servo_t *servo, uint us) {
    int index = (int)(servo - servos);
    if (us && !servo->pulse_us) {
        pending_pulse[index] = us;
        return;
    }
    pending_pulse[index] = 0;
    write_pulse(servo, us);
}



static void servo_startup_update(void) {
    uint32_t now = (uint32_t)to_ms_since_boot(get_absolute_time());
    if (servo_started && (uint32_t)(now - last_servo_start) < SERVO_START_GAP_MS)
        return;
    for (int i = 0; i < SERVO_COUNT; ++i) {
        if (!pending_pulse[i]) continue;
        write_pulse(&servos[i], pending_pulse[i]);
        pending_pulse[i] = 0;
        last_servo_start = now;
        servo_started = true;
        break; // At most one newly enabled joint per interval.
    }
}

// ################## BEGIN AI-GENERATED CODE ##################
// Ported from the user-supplied Sesame movement sequences
// ("REMASTERED MOVEMENT BY @SAIREOUS", FAST V5).
// Servo order exactly matches the supplied enum: R1,R2,L1,L2,R4,R3,L3,L4.
// -1 leaves a servo at its previous target, just like omitted setServoAngle calls.
#define TICK_MS 20u
#define SLEW_US 20u  // Gradual stand/lie entry; gait frames use source targets directly.
static uint frame_delay_ms = 250u; // Source declares frameDelay but omits its value.
static const int stand_angles[SERVO_COUNT] = {135,45,45,135,0,180,0,180};
static const int prepare_angles[SERVO_COUNT] = {-1,-1,-1,-1,-1,143,-1,148};
static const int gait_frames[4][4][SERVO_COUNT] = {
    { // Forward
        {170,18,78,106,-1,-1,-1,-1},
        {-1,-1,-1,-1,42,171,38,176},
        {102,76,10,164,-1,-1,-1,-1},
        {-1,-1,-1,-1,14,143,10,148},
    },
    { // Backward
        {102,76,10,164,-1,-1,-1,-1},
        {-1,-1,-1,-1,42,171,38,176},
        {170,18,78,106,-1,-1,-1,-1},
        {-1,-1,-1,-1,14,143,10,148},
    },
    { // Left
        {166,18,12,160,-1,-1,-1,-1},
        {-1,-1,-1,-1,42,171,38,176},
        {102,76,78,106,-1,-1,-1,-1},
        {-1,-1,-1,-1,14,143,10,148},
    },
    { // Right
        {102,76,78,106,-1,-1,-1,-1},
        {-1,-1,-1,-1,42,171,38,176},
        {170,18,10,164,-1,-1,-1,-1},
        {-1,-1,-1,-1,14,143,10,148},
    },
};

// Dance angles ported from Sesame runDancePose().
// Servo order: R1, R2, L1, L2, R4, R3, L3, L4

#define DANCE_FRAME_MS 300u
#define DANCE_CYCLES 5

static const int dance_start_angles[SERVO_COUNT] = {
    90, 90, 90, 90, 160, 160, 10, 10
};

static const int dance_frames[2][SERVO_COUNT] = {
    {90, 90, 90, 90, 115, 115, 10, 10},
    {90, 90, 90, 90, 160, 160, 65, 65}
};

// Wave: lift the front-right leg and swing it back and forth.
// Assumes R1/R3 are the FRONT right hip/leg ("upper" in the schematic),
// R3 = 180 is leg down, 90 is level, below 90 is raised.
// R1 increasing swings the right front leg toward the front.
#define WAVE_FRAME_MS 250u
#define WAVE_CYCLES 4

static const int wave_start_angles[SERVO_COUNT] = {
    150, 45, 45, 135, 0, 60, 0, 180
};

static const int wave_frames[2][SERVO_COUNT] = {
    {170, -1, -1, -1, -1, 50, -1, -1},
    {120, -1, -1, -1, -1, 70, -1, -1}
};

// Splay: belly down, front legs stretched forward, back legs out to the sides.
// Hip 90 = straight out sideways (same as LIE). R1 170 / L1 10 = pointing
// forward (kept off the 0/180 end stops). Outer joints 90 = leg level.
static const int splay_angles[SERVO_COUNT] = {
    170, 90, 10, 90, 90, 90, 90, 90
};

// Slap: the wake-up gesture for the follower. Raise the front-right leg and
// swat it twice. Assumes R1/R3 are the FRONT right hip/leg; R3 180 = leg
// down, lower = raised; R1 increasing swings that leg toward the front.
#define SLAP_FRAME_MS 150u
#define SLAP_CYCLES 2

static const int slap_start_angles[SERVO_COUNT] = {
    150, 45, 45, 135, 0, 60, 0, 180
};

static const int slap_frames[2][SERVO_COUNT] = {
    {175, -1, -1, -1, -1, 45, -1, -1},
    {115, -1, -1, -1, -1, 75, -1, -1}
};


// New motions use the OLED end as front: R2/R4 and L2/L4.
// Rear legs are R1/R3 and L1/L3. Array order: R1,R2,L1,L2,R4,R3,L3,L4.
// Tune endpoints in these tables, durations below, and cycle counts here.
#define SCISSOR_MS 500u
#define SCISSOR_CYCLES 5u
#define DRAG_LIFT_MS 150u
#define DRAG_SWING_MS 400u
#define DRAG_CYCLES 5u
#define SNOW_ANGEL_MS 600u
#define SNOW_ANGEL_CYCLES 5u

typedef struct {
    int angles[SERVO_COUNT];
    uint32_t duration_ms;
} pose_frame_t;
typedef struct {
    const int *entry;
    const pose_frame_t *frames;
    uint frame_count, cycles;
} pose_sequence_t;

// Hardware correction: R1/R3 and L1/L3 support the body. The OTHER
// pair, R2/R4 and L2/L4, lies flat and sweeps. Mirrored closed angles 10/170.
static const int scissor_entry[] = {135,10,45,170,90,180,0,90};
static const pose_frame_t scissor_frames[] = {
    {{135,90,45,90,90,180,0,90}, SCISSOR_MS},
    {{135,10,45,170,90,180,0,90}, SCISSOR_MS},
};
static const int drag_entry[] = {170,45,10,135,0,90,90,180};
static const pose_frame_t drag_frames[] = {
    {{170,45,10,135,10,90,90,145}, DRAG_LIFT_MS},
    // L2 decreases while L4 is lifted; grounded R2 decreases to push.
    {{90,20,90,110,10,90,90,145}, DRAG_SWING_MS},
    {{90,20,90,110,10,90,90,175}, DRAG_LIFT_MS},
    {{90,20,90,110,35,90,90,175}, DRAG_LIFT_MS},
    // R2 increases while R4 is lifted; grounded L2 increases to push.
    // Corrected R2's supplied 70->20 order to match the existing forward gait.
    {{170,70,10,160,35,90,90,175}, DRAG_SWING_MS},
    {{170,70,10,160,5,90,90,175}, DRAG_LIFT_MS},
};
static const int snow_entry[] = {170,10,10,170,90,90,90,90};
static const pose_frame_t snow_frames[] = {
    {{90,90,90,90,90,90,90,90}, SNOW_ANGEL_MS},
    {{170,10,10,170,90,90,90,90}, SNOW_ANGEL_MS},
};
// Displacements from straight-down, NOT relative to CRAB_EXTENDED_DEG.
// For first hardware tests, set CRAB_CROUCH_DEG to 30 or 40.
#define CRAB_CROUCH_DEG 70
#define CRAB_EXTENDED_DEG 5
#define CRAB_LEAN_MS 180u
#define CRAB_BOUNCE_MS 80u
#define CRAB_CYCLES 8u
_Static_assert(CRAB_EXTENDED_DEG >= 0 && CRAB_EXTENDED_DEG <= CRAB_CROUCH_DEG &&
               CRAB_CROUCH_DEG <= 90, "Crab angles must satisfy 0 <= extended <= crouch <= 90");
_Static_assert(CRAB_LEAN_MS > 0 && CRAB_BOUNCE_MS > 0 && CRAB_CYCLES > 0,
               "Crab phase durations and repetition count must be positive");
// Horizontal joints never sweep: lean/bounce uses only vertical joints.
// Mirror around 90: R4/L3 extend at 0, R3/L4 extend at 180.
static const pose_frame_t crab_rave_frames[] = {
    {{135,45,45,135,CRAB_EXTENDED_DEG,180-CRAB_EXTENDED_DEG,
                    CRAB_CROUCH_DEG,180-CRAB_CROUCH_DEG}, CRAB_LEAN_MS},
    {{135,45,45,135,CRAB_EXTENDED_DEG,180-CRAB_EXTENDED_DEG,
                    CRAB_EXTENDED_DEG,180-CRAB_EXTENDED_DEG}, CRAB_BOUNCE_MS},
    {{135,45,45,135,CRAB_CROUCH_DEG,180-CRAB_CROUCH_DEG,
                    CRAB_EXTENDED_DEG,180-CRAB_EXTENDED_DEG}, CRAB_LEAN_MS},
    {{135,45,45,135,CRAB_EXTENDED_DEG,180-CRAB_EXTENDED_DEG,
                    CRAB_EXTENDED_DEG,180-CRAB_EXTENDED_DEG}, CRAB_BOUNCE_MS},
};

static const pose_sequence_t custom_sequences[] = {
    {scissor_entry, scissor_frames, 2, SCISSOR_CYCLES},
    {drag_entry, drag_frames, 6, DRAG_CYCLES},
    {snow_entry, snow_frames, 2, SNOW_ANGEL_CYCLES},
    {stand_angles, crab_rave_frames, 4, CRAB_CYCLES},
};
static int custom_step;
static uint32_t custom_started;
static uint custom_from[SERVO_COUNT];

static int dance_step; // Shared by dance, wave and slap sequences.

typedef enum {
    HOLD,
    STAND,
    LIE,
    DANCE,
    WAVE,
    SPLAY,
    SLAP,
    SCISSOR,
    DRAGWALK,
    SNOWANGEL,
    CRABRAVE,
    FORWARD,
    BACKWARD,
    LEFT,
    RIGHT
} motion_t;

static motion_t motion = HOLD;

static const char *motion_names[] = {
    "hold",
    "stand",
    "lie",
    "dance",
    "wave",
    "splay",
    "slap",
    "scissor",
    "dragwalk",
    "snowangel",
    "crabrave",
    "forward",
    "backward",
    "left",
    "right"
};

static uint32_t next_tick, next_frame;
static int gait_step; // -1: move to stand; 0: prepare; 1..4: repeating frames.
static uint target[SERVO_COUNT];
static uni_hid_device_t *controller;
static bool controller_armed;
static uint16_t previous_buttons;
static uint8_t previous_dpad;

static motion_t stick_motion = HOLD;
static bool dab_active = false;
// ################## END AI-GENERATED CODE ##################


static void stop_motion(void) {
    motion = HOLD;
    // Disabled joints must not wake up after STOP, disconnect, or manual takeover.
    dab_active = false;
    memset(pending_pulse, 0, sizeof(pending_pulse));
}



// Serial commands and B require neutral before the stick can take control again.

static void controller_release(void) {
    controller_armed = false;
    stick_motion = HOLD;
}



static uint angle_pulse(int index, int angle) {
    return servos[index].min_us +
        ((uint)angle * (servos[index].max_us - servos[index].min_us) + 90u) / 180u;
}



static void apply_frame(const int angles[SERVO_COUNT]) {
    for (int i = 0; i < SERVO_COUNT; ++i) {
        if (angles[i] < 0) continue;
        target[i] = angle_pulse(i, angles[i]);
        set_pulse(&servos[i], target[i]);
    }
}



// ################## BEGIN AI-GENERATED CODE ##################
static void start_motion(motion_t requested) {
    // A steering change while already walking keeps the phase rhythm.
    dab_active = false;
    if (motion >= FORWARD && requested >= FORWARD && gait_step >= 0) {
        motion = requested;
        printf("Motion: %s\n", motion_names[motion]);
        return;
    }

    motion = requested;
    gait_step = -1;

    next_frame = (uint32_t)to_ms_since_boot(get_absolute_time());



    dance_step = -1;
    custom_step = -1;


    for (int i = 0; i < SERVO_COUNT; ++i) {
        int angle;

        if (motion == LIE) {
            angle = 90;
        }
    // Only the original dance uses dance_start_angles. Custom poses below
    // must enter their own stance directly, not pass through this pose.
    else if (motion == DANCE) {

            angle = dance_start_angles[i];
        }
        else if (motion == SLAP) {
            angle = slap_start_angles[i];
        }
        else if (motion >= SCISSOR && motion <= CRABRAVE) {
            angle = custom_sequences[motion - SCISSOR].entry[i];
        }
        else if (motion == WAVE) {
            angle = wave_start_angles[i];
        }
        else if (motion == SPLAY) {
            angle = splay_angles[i];
        }
        else {
            angle = stand_angles[i];
        }

        target[i] = angle_pulse(i, angle);
    }


    printf("Motion: %s (frame %u ms)\n",
           motion_names[motion], frame_delay_ms);

    for (int i = 0; i < SERVO_COUNT; ++i)
        if (!servos[i].pulse_us) {
            puts("Support body: a disabled servo has no known position.");
            break;
        }
}
// ################## END AI-GENERATED CODE ##################


// Same entry point style as the supplied Sesame functions, without blocking.


static void runScissorPose(void) { start_motion(SCISSOR); }

static void runDragWalkPose(void) { start_motion(DRAGWALK); }

static void runSnowAngelPose(void) { start_motion(SNOWANGEL); }

static void runCrabRavePose(void) { start_motion(CRABRAVE); }




// ################## BEGIN AI-GENERATED CODE ##################
static void custom_begin_frame(uint32_t now) {
    const pose_sequence_t *seq = &custom_sequences[motion - SCISSOR];
    const pose_frame_t *frame = &seq->frames[custom_step % seq->frame_count];
    custom_started = now;
    for (int i = 0; i < SERVO_COUNT; ++i) {
        custom_from[i] = servos[i].pulse_us;
        target[i] = angle_pulse(i, frame->angles[i]);
    }
}
// ################## END AI-GENERATED CODE ##################


// Interpolate each timed phase instead of jumping the full 80-degree sweep.
// Entry uses the existing slew limit and staggered activation. Phase timing
// is independent of Bluetooth packets, serial input, and OLED transfers.

// ################## BEGIN AI-GENERATED CODE ##################
static void custom_update(uint32_t now) {
    const pose_sequence_t *seq = &custom_sequences[motion - SCISSOR];
    const pose_frame_t *frame = &seq->frames[custom_step % seq->frame_count];
    uint32_t elapsed = now - custom_started;
    if (elapsed > frame->duration_ms) elapsed = frame->duration_ms;
    for (int i = 0; i < SERVO_COUNT; ++i) {
        int32_t delta = (int32_t)target[i] - (int32_t)custom_from[i];
        int32_t pulse = (int32_t)custom_from[i] +
            (int32_t)((int64_t)delta * elapsed / frame->duration_ms);
        set_pulse(&servos[i], (uint)pulse);
    }
    if (elapsed == frame->duration_ms) {
        if (++custom_step >= (int)(seq->frame_count * seq->cycles)) {
            start_motion(STAND);
            puts("Custom motion complete; returning to stand.");
        } else custom_begin_frame(now);
    }
}

// ---- Follow the leader (see sesame_link.h) ----
// Boots asleep in the splay pose. A leader that comes close (strong signal)
// and slaps wakes it a few seconds after the slap ends; it then copies every
// move the leader broadcasts.
// Any manual input (controller or serial) takes over and ignores the leader;
// B or "sleep" puts it back to sleep, waiting for the next slap.
typedef enum { FOLLOW_ASLEEP, FOLLOW_ON, FOLLOW_OFF } follow_mode_t;
static follow_mode_t follow_mode = FOLLOW_ASLEEP;
static const char *follow_mode_names[] = {
    "asleep, waiting for a slap", "following the leader", "manual (ignoring the leader)"
};

#define LEADER_TIMEOUT_MS 7000u  // Silence this long while following -> sleep.
#define MESSAGE_MS 4000u         // How long the OLED shows a text message.
#define WAKE_DELAY_MS 3000u      // Stay asleep this long after the slap ends.
#define WAKE_FACE_MS 1500u
#define RSSI_NONE (-127)

// How long the follower waits before copying each leader move, so it looks
// like it is watching and then trying to copy. 0 = copy instantly.
// Change the default here, or live over USB serial: "delay 800".
#define MIMIC_DELAY_MS 500u
static uint mimic_delay_ms = MIMIC_DELAY_MS;
// Signal strength (dBm) the leader must reach to count as "close enough".
// Closer = higher (less negative). Tune with the serial command "near".
static int wake_rssi = -60;
static int leader_rssi = RSSI_NONE;  // Smoothed.
static uint32_t leader_last_ms;
static link_move_t leader_move = LINK_HOLD;
static bool leader_dab;
static bool far_slap_reported;
static bool slapped;           // A close slap was felt; waiting to wake.
static bool slap_ended;        // ...and the leader has finished slapping,
static uint32_t slap_end_ms;   // at this time.
static uint32_t wake_face_until;
static const char *sleep_reason = "power-on or reboot";
static const char *reset_reason = "unknown";
static const char *reset_short = "UNKNOWN"; // For the OLED.
// ################## END AI-GENERATED CODE ##################


static uint32_t now_ms(void) {
    return (uint32_t)to_ms_since_boot(get_absolute_time());
}


// ################## BEGIN AI-GENERATED CODE ##################
static bool leader_recent(uint32_t now) {
    return leader_rssi != RSSI_NONE &&
           (uint32_t)(now - leader_last_ms) < LEADER_TIMEOUT_MS;
}

// Leader moves waiting to be copied, oldest first, each with its due time.
#define MIMIC_QUEUE 8
typedef struct { link_move_t move; bool dab; uint32_t due; } mimic_step_t;
static mimic_step_t mimic_queue[MIMIC_QUEUE];
static int mimic_head, mimic_count;

static void mimic_clear(void) {
    mimic_count = 0;
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void mimic_later(link_move_t move, bool dab, uint32_t now) {
    mimic_step_t step = {move, dab, now + mimic_delay_ms};
    if (mimic_count == MIMIC_QUEUE) {
        // Full (very fast button mashing): the newest move replaces the last.
        mimic_queue[(mimic_head + mimic_count - 1) % MIMIC_QUEUE] = step;
        return;
    }
    mimic_queue[(mimic_head + mimic_count) % MIMIC_QUEUE] = step;
    ++mimic_count;
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void fall_asleep(const char *why) {
    mimic_clear();
    follow_mode = FOLLOW_ASLEEP;
    slapped = false;
    sleep_reason = why;
    start_motion(SPLAY);
    printf("Asleep (%s). Waiting for the leader to come close (%d dBm) and slap.\n",
           why, wake_rssi);
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void manual_takeover(void) {
    if (follow_mode == FOLLOW_OFF) return;
    mimic_clear();
    follow_mode = FOLLOW_OFF;
    puts("Manual control: ignoring the leader. B or 'sleep' waits for it again.");
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void mimic(link_move_t move) {
    static const motion_t copy[LINK_MOVE_COUNT] = {
        [LINK_HOLD] = HOLD,         [LINK_STAND] = STAND,
        [LINK_LIE] = LIE,           [LINK_DANCE] = DANCE,
        [LINK_FORWARD] = FORWARD,   [LINK_BACKWARD] = BACKWARD,
        [LINK_LEFT] = LEFT,         [LINK_RIGHT] = RIGHT,
        [LINK_SLAP] = SLAP, [LINK_SLEEP] = SPLAY,
        [LINK_SCISSOR] = SCISSOR,   [LINK_DRAGWALK] = DRAGWALK,
        [LINK_SNOWANGEL] = SNOWANGEL, [LINK_CRABRAVE] = CRABRAVE,
    };
    if (move == LINK_HOLD) {
        stop_motion();
        puts("Leader stopped; holding pose.");
    } else if (copy[move] != motion) {
        start_motion(copy[move]);
    }
}
// ################## END AI-GENERATED CODE ##################


// Copies every queued leader move whose delay is over.

// ################## BEGIN AI-GENERATED CODE ##################
static void mimic_due(uint32_t now) {
    while (mimic_count && (int32_t)(now - mimic_queue[mimic_head].due) >= 0) {
        mimic_step_t step = mimic_queue[mimic_head];
        mimic_head = (mimic_head + 1) % MIMIC_QUEUE;
        --mimic_count;
        mimic(step.move);
        dab_active = step.dab;
    }
}
// ################## END AI-GENERATED CODE ##################


// One decoded leader packet. rssi is in dBm.

// ################## BEGIN AI-GENERATED CODE ##################
static void leader_heard(const link_packet_t *p, int rssi, uint32_t now) {
    leader_rssi = leader_recent(now) ? (3 * leader_rssi + rssi) / 4 : rssi;
    leader_last_ms = now;
    link_move_t previous = leader_move;
    bool previous_dab = leader_dab;
    leader_move = p->move;
    leader_dab = p->dab;

    // A persistent sleep advertisement cancels queued copies and wake countdowns.
    // Manual control on the follower still has priority over wireless commands.
    if (p->move == LINK_SLEEP) {
        if (follow_mode != FOLLOW_OFF) {
            if (follow_mode != FOLLOW_ASLEEP || slapped)
                fall_asleep("leader right-stick sleep button");
            wake_face_until = 0;
        }
        return;
    }
    if (follow_mode == FOLLOW_ASLEEP) {
        if (p->move != LINK_SLAP) {
            far_slap_reported = false;
            // The slap just finished: start the wake-up countdown.
            if (slapped && !slap_ended) {
                slap_ended = true;
                slap_end_ms = now;
            }
            return;
        }
        if (!slapped) {
            if (leader_rssi < wake_rssi) {
                if (!far_slap_reported) {
                    printf("Leader slapped at %d dBm: too far (wakes at %d dBm).\n",
                           leader_rssi, wake_rssi);

                    // OLED stays on the face; RSSI diagnostics remain on USB serial.

                }
                far_slap_reported = true;
                return;
            }
            slapped = true;
            printf("Slapped (leader at %d dBm). Waking %u s after the slap ends.\n",
                   leader_rssi, WAKE_DELAY_MS / 1000u);

            // OLED stays on the face; RSSI diagnostics remain on USB serial.

        }
        slap_ended = false; // Still slapping (or slapping again): restart the wait.
        return;
    }
    if (follow_mode != FOLLOW_ON) return;

    if (p->frame_ms >= 80 && p->frame_ms <= 2000)
        frame_delay_ms = p->frame_ms; // Walk at the leader's pace.
    if (p->move != previous || p->dab != previous_dab)
        mimic_later(p->move, p->dab, now);
    mimic_due(now); // Right away when the delay is 0.
}
// ################## END AI-GENERATED CODE ##################



static void wake_up(uint32_t now) {
    follow_mode = FOLLOW_ON;
    slapped = false;
    wake_face_until = now + WAKE_FACE_MS;
    puts("Awake! Following the leader.");
    mimic_clear();
    start_motion(STAND);
    // Join in if the leader already started something else while we woke.
    if (leader_move != LINK_STAND && leader_move != LINK_HOLD)
        mimic_later(leader_move, leader_dab, now);
    mimic_due(now);
}


// Called every app tick: wake-up countdown, and sleep if the leader goes quiet.

// ################## BEGIN AI-GENERATED CODE ##################
static void follow_update(void) {
    uint32_t now = now_ms();
    if (follow_mode == FOLLOW_ASLEEP && slapped) {
        if (!leader_recent(now)) {
            slapped = false;
            puts("Leader left before I woke up; staying asleep.");
        } else if (slap_ended && (uint32_t)(now - slap_end_ms) >= WAKE_DELAY_MS) {
            wake_up(now);
        }
        return;
    }
    if (follow_mode == FOLLOW_ON && !leader_recent(now)) {
        printf("Lost the leader: nothing heard for %lu ms.\n",
               (unsigned long)(now - leader_last_ms));
        fall_asleep("lost the leader's signal for 7 s");

        // Keep the sleeping face visible after losing the leader.

        return;
    }
    if (follow_mode == FOLLOW_ON)
        mimic_due(now);
}
// ################## END AI-GENERATED CODE ##################


// Why the chip last reset. A brownout means the supply dipped (often servos).

// ################## BEGIN AI-GENERATED CODE ##################
static void read_reset_reason(void) {
#if PICO_RP2350
    uint32_t r = powman_hw->chip_reset;
    if (r & POWMAN_CHIP_RESET_HAD_BOR_BITS) {
        reset_reason = "BROWNOUT: the Pico's power dipped (check the servo supply)";
        reset_short = "BROWNOUT";
    } else if (r & POWMAN_CHIP_RESET_HAD_POR_BITS) {
        reset_reason = "power-on";
        reset_short = "POWER ON";
    } else if (r & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) {
        reset_reason = "RUN/reset pin";
        reset_short = "RESET PIN";
    } else {
        reset_reason = "software, watchdog, debugger or USB flashing";
        reset_short = "SOFTWARE";
    }
#endif
}

static btstack_packet_callback_registration_t link_hci_registration;

// Sees every BLE advertisement Bluepad32's scan picks up; keeps the leader's.
// ################## END AI-GENERATED CODE ##################

// ################## BEGIN AI-GENERATED CODE ##################
static void link_packet_handler(uint8_t packet_type, uint16_t channel,
                                uint8_t *packet, uint16_t size) {
    (void)channel;
    (void)size;
    if (packet_type != HCI_EVENT_PACKET ||
        hci_event_packet_get_type(packet) != GAP_EVENT_ADVERTISING_REPORT)
        return;
    link_packet_t p;
    if (!link_decode(gap_event_advertising_report_get_data(packet),
                     gap_event_advertising_report_get_data_length(packet), &p))
        return;
    leader_heard(&p, (int8_t)gap_event_advertising_report_get_rssi(packet), now_ms());
}

// Bluepad32 normalizes stick axes to approximately -512..511.
// Up is negative Y. A 20% dead zone avoids movement from stick drift.
#define STICK_DEADZONE 100
// ################## END AI-GENERATED CODE ##################


static motion_t joystick_motion(int32_t x, int32_t y) {
    int32_t ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    if (ax <= STICK_DEADZONE && ay <= STICK_DEADZONE) return HOLD;
    if (ay >= ax) return y < 0 ? FORWARD : BACKWARD;
    return x < 0 ? LEFT : RIGHT;
}



// Scan BLE only, nonstop. Bluepad32's usual scan also searches for classic
// Bluetooth controllers for ~3.8 s out of every ~5 s, and during that search
// the radio barely hears the leader. Newer Xbox controllers (firmware 5+)
// use BLE, so they still connect.

// ################## BEGIN AI-GENERATED CODE ##################
static void scan_ble(void) {
    uni_bt_le_scan_start();
}

static void bluetooth_ready(void) {
    uni_hid_device_set_allowed_types(UNI_HID_DEVICE_TYPE_GAMEPAD);
    // Keep stored pairing keys across boots; do not erase them here.
    scan_ble();
    puts("Bluetooth ready. Turn on Xbox controller and hold its Pair button.");
}



// ################## BEGIN AI-GENERATED CODE ##################
static uni_error_t controller_ready(uni_hid_device_t *d) {
    if (controller || uni_hid_device_is_virtual_device(d) ||
        d->controller_type != CONTROLLER_TYPE_XBoxOneController)
        return UNI_ERROR_INVALID_CONTROLLER;
    controller = d;
    previous_buttons = 0;
    previous_dpad = 0;

    controller_release();
    // A connection must not resume an old serial or walking command.
    // Sleeping or following the leader carries on.
    if (follow_mode == FOLLOW_OFF) stop_motion();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    puts("Xbox connected. Center the left stick, then push it to walk.");
    return UNI_ERROR_SUCCESS;
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void controller_disconnected(uni_hid_device_t *d) {
    if (d != controller) return;
    controller = NULL;
    previous_buttons = 0;
    previous_dpad = 0;

    controller_release();
    if (follow_mode == FOLLOW_OFF) {
        stop_motion();
        puts("Xbox disconnected; motion stopped. Scanning for reconnect.");
    } else {
        puts("Xbox disconnected. Scanning for reconnect.");
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    scan_ble();
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void controller_data(uni_hid_device_t *d,
                            uni_controller_t *ctl) {

    if (d != controller ||
        ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD)
        return;

    const uni_gamepad_t *gp = &ctl->gamepad;

    bool x_pressed = (gp->buttons & BUTTON_X) &&
                     !(previous_buttons & BUTTON_X);


    bool y_pressed = (gp->buttons & BUTTON_Y) &&
                     !(previous_buttons & BUTTON_Y);

    bool a_pressed = (gp->buttons & BUTTON_A) &&
                     !(previous_buttons & BUTTON_A);

    bool b_pressed = (gp->buttons & BUTTON_B) &&
                     !(previous_buttons & BUTTON_B);


    bool rb_pressed = (gp->buttons & BUTTON_SHOULDER_R) &&
                  !(previous_buttons & BUTTON_SHOULDER_R);

    bool lb_pressed = (gp->buttons & BUTTON_SHOULDER_L) &&
                      !(previous_buttons & BUTTON_SHOULDER_L);
    uint8_t dpad_pressed = gp->dpad & (uint8_t)~previous_dpad;
    previous_dpad = gp->dpad;
    previous_buttons = gp->buttons;

    motion_t requested = joystick_motion(
        gp->axis_x, gp->axis_y
    );

    if (!controller_armed) {
        if (requested == HOLD)
            controller_armed = true;

        return;
    }

    if (rb_pressed && requested == HOLD &&
        (motion == HOLD || motion == STAND)) {

        dab_active = !dab_active;

        if (dab_active) {
            puts("Xbox RB: Anya dabbing!");
        }
        else {
            puts("Xbox RB: Dab cancelled.");
        }

        return;
    }


    // Y: start dancing or return to stand.
    if (y_pressed) {
        manual_takeover();
        start_motion(motion == DANCE ? STAND : DANCE);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }

    // A: wave the front-right leg (or cancel a wave in progress).
    if (a_pressed) {
        manual_takeover();
        start_motion(motion == WAVE ? STAND : WAVE);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }

    // B: go to sleep (splay) and wait for the leader's slap, or wake by hand.
    if (b_pressed) {
        if (follow_mode == FOLLOW_ASLEEP) {
            manual_takeover();
            start_motion(STAND);
        } else {
            fall_asleep("B button");
        }

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }


    // Existing A wave and B sleep/wake controls are preserved.
    if (lb_pressed) {
        manual_takeover();
        start_motion(motion == SLAP ? STAND : SLAP);
        stick_motion = HOLD;
        controller_armed = requested == HOLD;
        return;
    }
    if (dpad_pressed & (DPAD_UP | DPAD_LEFT | DPAD_RIGHT | DPAD_DOWN)) {
        manual_takeover();
        motion_t chosen = (dpad_pressed & DPAD_UP) ? SCISSOR :
                          (dpad_pressed & DPAD_LEFT) ? DRAGWALK :
                          (dpad_pressed & DPAD_RIGHT) ? SNOWANGEL : CRABRAVE;
        if (motion == chosen) start_motion(STAND);
        else if (chosen == SCISSOR) runScissorPose();
        else if (chosen == DRAGWALK) runDragWalkPose();
        else if (chosen == SNOWANGEL) runSnowAngelPose();
        else runCrabRavePose();
        stick_motion = HOLD;
        controller_armed = requested == HOLD;
        return;
    }
    if (gp->dpad & (DPAD_UP | DPAD_LEFT | DPAD_RIGHT | DPAD_DOWN)) return;

    // X: toggle between lying down and standing.
    if (x_pressed) {
        manual_takeover();
        start_motion(motion == LIE ? STAND : LIE);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }


    if (gp->buttons & (BUTTON_X | BUTTON_Y | BUTTON_A | BUTTON_B))
        return;


    if (requested == stick_motion)
        return;

    stick_motion = requested;
    manual_takeover();

    if (requested == HOLD) {
        start_motion(STAND);
        puts("Stick centered; returning to stand.");
    }
    else {
        start_motion(requested);
    }
}
// ################## END AI-GENERATED CODE ##################


// ################## BEGIN AI-GENERATED CODE ##################
static void bluetooth_init(int argc, const char **argv) {
    (void)argc;
    (void)argv;
    // Runs before Bluepad32's Bluetooth setup: leave classic Bluetooth off so
    // the radio's time goes to hearing the leader (see scan_ble).
    uni_bt_bredr_set_enabled(false);
}

static void controller_connected(uni_hid_device_t *d) {
    (void)d; // Wait for controller_ready before accepting input.
}

static void controller_event(uni_platform_oob_event_t event, void *data) {
    if (event == UNI_PLATFORM_OOB_GAMEPAD_SYSTEM_BUTTON && data == controller) {
        manual_takeover();
        stop_motion();
        controller_release();
        puts("Xbox button: stopped. Center stick to resume.");
    }
}

static struct uni_platform xbox_platform = {
    .name = "Sesame Xbox",
    .init = bluetooth_init,
    .on_init_complete = bluetooth_ready,
    .on_device_connected = controller_connected,
    .on_device_ready = controller_ready,
    .on_device_disconnected = controller_disconnected,
    .on_controller_data = controller_data,
    .on_oob_event = controller_event,
};

static void motion_update(void) {
    uint32_t now = (uint32_t)to_ms_since_boot(get_absolute_time());
    if ((int32_t)(now - next_tick) < 0) return;
    next_tick = now + TICK_MS;
    if (motion == HOLD) return;

    if (motion >= SCISSOR && motion <= CRABRAVE && custom_step >= 0) {
        custom_update(now);
        return;
    }
    if ((motion == DANCE || motion == WAVE || motion == SLAP) && dance_step >= 0) {
        bool wave = motion == WAVE;
        bool slap = motion == SLAP;
        uint frame_ms = slap ? SLAP_FRAME_MS : wave ? WAVE_FRAME_MS : DANCE_FRAME_MS;

        // Wait until the next frame is due.
        if ((int32_t)(now - next_frame) < 0)
            return;

        // Fixed number of cycles, two frames per cycle.
        if (dance_step >= (slap ? SLAP_CYCLES : wave ? WAVE_CYCLES : DANCE_CYCLES) * 2) {
            start_motion(STAND);
            puts(slap ? "Slap complete!" : wave ? "Wave complete!" : "Dance complete!");
            return;
        }

        // Alternate between frame 0 and frame 1.
        apply_frame(slap ? slap_frames[dance_step % 2] :
                    wave ? wave_frames[dance_step % 2] : dance_frames[dance_step % 2]);

        dance_step++;

        next_frame = now + frame_ms;

        return;
    }


    if (motion >= FORWARD && gait_step >= 0) {
        if ((int32_t)(now - next_frame) < 0) return;
        if (gait_step == 0) {
            apply_frame(prepare_angles);
            gait_step = 1;
        } else {
            apply_frame(gait_frames[motion - FORWARD][gait_step - 1]);
            gait_step = gait_step == 4 ? 1 : gait_step + 1;
        }
        // Advance once per deadline; never skip a support exchange to catch up.
        next_frame = now + frame_delay_ms;
        return;
    }

    bool settled = true;
    for (int i = 0; i < SERVO_COUNT; ++i) {
        uint current = servos[i].pulse_us, wanted = target[i];
        // Pulses-off does not reveal the physical shaft position.
        if (current && wanted > current && wanted - current > SLEW_US)
            wanted = current + SLEW_US;
        else if (current && current > wanted && current - wanted > SLEW_US)
            wanted = current - SLEW_US;
        set_pulse(&servos[i], wanted);
        if (servos[i].pulse_us != target[i]) settled = false;
    }

    if (motion >= SCISSOR && motion <= CRABRAVE && settled && custom_step == -1) {
        custom_step = 0;
        custom_begin_frame(now);
        return;
    }
    if ((motion == DANCE || motion == WAVE || motion == SLAP) && settled && dance_step == -1) {
        dance_step = 0;
        next_frame = now + (motion == SLAP ? SLAP_FRAME_MS : motion == WAVE ? WAVE_FRAME_MS : DANCE_FRAME_MS);
        return;
    }
    if (motion >= FORWARD && settled && (int32_t)(now - next_frame) >= 0) {
        gait_step = 0;
        next_frame = now; // Preparation on the next tick, then source phase order.
    }
}
// ################## END AI-GENERATED CODE ##################


static void init_servos(void) {
    // One counter tick per microsecond, using the actual system clock.
    // GP2/3, GP4/5, GP6/7, GP8/9 share slices, but have separate A/B outputs.
    // Configure each slice ONCE so initializing B never resets channel A.
    uint32_t configured = 0;
    for (int i = 0; i < SERVO_COUNT; ++i) {
        uint slice = pwm_gpio_to_slice_num(servos[i].gpio);
        if (!(configured & (1u << slice))) {
            pwm_config config = pwm_get_default_config();
            pwm_config_set_clkdiv(&config, (float)clock_get_hz(clk_sys) / 1000000.0f);
            pwm_config_set_wrap(&config, FRAME_US - 1);
            pwm_init(slice, &config, false);
            pwm_set_both_levels(slice, 0, 0);
            configured |= 1u << slice;
        }
        gpio_set_function(servos[i].gpio, GPIO_FUNC_PWM);
    }
    pwm_set_mask_enabled(configured);
}




// ################## BEGIN AI-GENERATED CODE ##################
static void help(void) {
    puts("Commands (press Enter):\n"
         "  forward / backward / left / right  continuous Sesame sequence\n"
         "  pair        forget Bluetooth bonds and scan again\n"
         "  frame 250   phase delay in ms (80..2000); smaller is faster\n"
         "  stop        freeze current commanded pose, keep holding torque\n"
         "  stand       move gradually to supplied standing pose\n"
         "  lie         move gradually to legs-out pose\n"
         "  scissor / dragwalk / snowangel / crabrave / slap  custom motions\n"
         "D-pad Up: scissor. Left: drag walk. Right: snow angel. Down: Crab Rave.\n"
         "LB: slap. Same button again cancels to stand; STOP freezes.\n"
         "  sleep       splay and wait for the leader to come close and slap\n"
         "  follow      wake now and copy the leader (no slap needed)\n"
         "  near -60    signal strength (dBm) that counts as close; -100..-20\n"
         "  delay 500   ms before copying each leader move; 0 = instantly\n"
         "  R1 90       nominal angle 0..180; also L1..L4, R1..R4\n"
         "  00 90       same, using schematic ID 00..07\n"
         "  us R1 1500  pulse width, within that servo's configured limits\n"
         "  L1 90 L3 45         move several servos together (up to all 8)\n"
         "  us L1 1500 L3 1600  same, using pulse widths\n"
         "  off R1      stop pulses for one servo\n"
         "  off         stop pulses for all eight servos\n"
         "  status      show wiring, limits and current pulse widths\n"
         "  help        show commands\n"
         "Xbox left stick: up/down/left/right. Center returns to stand.\n"
         "Xbox X: toggle lie/stand. Moving stick stands up, then walks.\n"
         "Xbox Y: dance / cancel dance.\n"
         "Xbox A: wave front-right leg / cancel wave.\n"
         "Xbox B: sleep and wait for the leader's slap / wake by hand.\n"
         "Boots asleep. A close leader slap wakes it 3 s after the slap ends;\n"
         "it then copies the leader. Sleeps again if the leader is silent 7 s.\n"
         "The OLED shows OUCH / TOO FAR with the signal, LOST LEADER, and\n"
         "STARTED with the reset reason after any reboot.\n"
         "Any other button, the stick or a serial move takes manual control.\n"
         "Xbox RB: toggle Anya dabbing.\n"
         "Xbox guide button: freeze current pose immediately.\n"
         "Starts with pulses OFF; enables one joint every 150 ms.\n"
         "Test one supported joint at a time.");
}
// ################## END AI-GENERATED CODE ##################


static int servo_index(const char *name) {
    for (int i = 0; i < SERVO_COUNT; ++i)
        if (!strcmp(name, servos[i].name)) return i;
    // Only accept the eight exact diagram IDs, not partially parsed numbers.
    if (strlen(name) == 2 && name[0] == '0' && name[1] >= '0' && name[1] <= '7')
        return name[1] - '0';
    return -1;
}

// Longest command: US plus a name and number for all eight servos.
#define MAX_ARGS (1 + 2 * SERVO_COUNT)


// ################## BEGIN AI-GENERATED CODE ##################
static void command(char *line) {
    char *args[MAX_ARGS];
    int count = 0;
    for (char *s = strtok(line, " \t"); s; s = strtok(NULL, " \t")) {
        if (count == MAX_ARGS) { puts("Too many arguments."); return; }
        args[count++] = s;
    }
    if (!count) return;
    if (count == 2 && !strcmp(args[0], "FRAME")) {
        char *end;
        long ms = strtol(args[1], &end, 10);
        if (!*args[1] || *end || ms < 80 || ms > 2000) {
            puts("Use frame 80..2000 (milliseconds). No change.");
            return;
        }
        frame_delay_ms = (uint)ms;
        printf("Phase delay: %u ms (takes effect at next phase).\n", frame_delay_ms);
        return;
    }
    if (count == 1 && !strcmp(args[0], "PAIR")) {
        stop_motion();
        controller_release();
        if (controller) uni_hid_device_disconnect(controller);
        uni_bt_del_keys_unsafe();
        scan_ble();
        puts("Pairing reset. Hold the Xbox controller's Pair button.");
        return;
    }
    if (count == 1 && !strcmp(args[0], "HELP")) { help(); return; }
    if (count == 2 && !strcmp(args[0], "NEAR")) {
        char *end;
        long dbm = strtol(args[1], &end, 10);
        if (!*args[1] || *end || dbm < -100 || dbm > -20) {
            puts("Use near -100..-20 (dBm; higher means closer). No change.");
            return;
        }
        wake_rssi = (int)dbm;
        printf("Wakes when the leader slaps at %d dBm or stronger.\n", wake_rssi);
        return;
    }
    if (count == 2 && !strcmp(args[0], "DELAY")) {
        char *end;
        long ms = strtol(args[1], &end, 10);
        if (!*args[1] || *end || ms < 0 || ms > 5000) {
            puts("Use delay 0..5000 (ms before copying each leader move). No change.");
            return;
        }
        mimic_delay_ms = (uint)ms;
        printf("Copies each leader move %u ms later.\n", mimic_delay_ms);
        return;
    }
    if (count == 1 && !strcmp(args[0], "SLEEP")) {
        controller_release();
        fall_asleep("sleep command");
        return;
    }
    if (count == 1 && !strcmp(args[0], "FOLLOW")) {
        controller_release();
        follow_mode = FOLLOW_ON;
        leader_last_ms = now_ms();
        if (leader_rssi == RSSI_NONE) leader_rssi = wake_rssi;
        start_motion(STAND);
        puts("Following the leader (sleeps again if it is silent for 7 s).");
        return;
    }
    if (count == 1) {
        if (!strcmp(args[0], "STOP")) {
            manual_takeover();
            controller_release();
            stop_motion();
            puts("Stopped; holding current commanded pose.");
            return;
        }

        const char *names[] = {
            "STAND", "LIE", "DANCE", "WAVE", "SPLAY", "SLAP",
            "SCISSOR", "DRAGWALK", "SNOWANGEL", "CRABRAVE", "FORWARD",
            "BACKWARD", "LEFT", "RIGHT"
        };

        for (int m = 0; m < (int)(sizeof(names) / sizeof(names[0])); ++m)
            if (!strcmp(args[0], names[m])) {
                manual_takeover();
                controller_release();
                start_motion((motion_t)(STAND + m));
                return;
            }
    }
    if (count == 1 && !strcmp(args[0], "STATUS")) {
        printf("Xbox: %s, stick: %s\n", controller ? "connected" : "not connected",
               controller_armed ? "ready" : "center to enable");
        printf("Motion: %s, phase delay: %u ms\n", motion_names[motion], frame_delay_ms);
        printf("Up %lu s. Last reset: %s.\n", (unsigned long)(now_ms() / 1000u),
               reset_reason);
        printf("Last fell asleep: %s.\n", sleep_reason);
        printf("Leader: %s%s; ", follow_mode_names[follow_mode],
               follow_mode == FOLLOW_ASLEEP && slapped ? " (slapped, waking soon)" : "");
        if (leader_rssi == RSSI_NONE)
            printf("never heard. Wakes at %d dBm.\n", wake_rssi);
        else
            printf("last heard %lu ms ago at %d dBm, move %s. Wakes at %d dBm.\n",
                   (unsigned long)(now_ms() - leader_last_ms), leader_rssi,
                   link_move_names[leader_move], wake_rssi);
        printf("Copy delay: %u ms (%d move(s) waiting).\n", mimic_delay_ms, mimic_count);
        for (int i = 0; i < SERVO_COUNT; ++i)
            printf("%02d %s GP%u: %u us (0=off), queued %u us, limits %u..%u us\n",
                   i, servos[i].name, servos[i].gpio, servos[i].pulse_us, pending_pulse[i],
                   servos[i].min_us, servos[i].max_us);
        return;
    }
    if (!strcmp(args[0], "OFF") && count <= 2) {
        int index = count == 2 ? servo_index(args[1]) : -1;
        if (count == 2 && index < 0) { puts("Unknown servo."); return; }
        manual_takeover();
        controller_release();
        stop_motion(); // Any valid OFF cancels automatic motion.
        for (int i = 0; i < SERVO_COUNT; ++i)
            if (count == 1 || i == index) set_pulse(&servos[i], 0);
        puts("Pulses off.");
        return;
    }
    // One or more "servo value" pairs, optionally after US.
    bool raw = !strcmp(args[0], "US");
    int first = raw ? 1 : 0;
    int pairs = (count - first) / 2;
    if (pairs < 1 || (count - first) % 2) { puts("Invalid command. Type help."); return; }

    // Check every pair before moving anything, so a typo moves nothing.
    int index[SERVO_COUNT];
    uint us[SERVO_COUNT];
    for (int p = 0; p < pairs; ++p) {
        char *name = args[first + 2 * p];
        char *number = args[first + 2 * p + 1];
        index[p] = servo_index(name);
        if (index[p] < 0) {
            printf("Unknown servo %s. Use R1..R4, L1..L4 or 00..07. No change.\n", name);
            return;
        }
        for (int q = 0; q < p; ++q)
            if (index[q] == index[p]) {
                printf("%s is listed twice. No change.\n", servos[index[p]].name);
                return;
            }
        // Require short, unsigned decimal input before calling strtol.
        if (strlen(number) > 5 || !*number) { puts("Invalid number. No change."); return; }
        for (char *s = number; *s; ++s)
            if (!isdigit((unsigned char)*s)) {
                puts("Use a whole positive number. No change.");
                return;
            }
        long value = strtol(number, NULL, 10);
        servo_t *servo = &servos[index[p]];
        if ((raw && ((uint)value < servo->min_us || (uint)value > servo->max_us)) ||
            (!raw && value > 180)) {
            printf("%s: outside configured range; no change.\n", servo->name);
            return;
        }
        us[p] = raw ? (uint)value : servo->min_us +
            ((uint)value * (servo->max_us - servo->min_us) + 90u) / 180u;
    }

    // A valid manual command takes control from the automatic gait.
    manual_takeover();
    controller_release();
    stop_motion();
    for (int p = 0; p < pairs; ++p) set_pulse(&servos[index[p]], us[p]);
    for (int p = 0; p < pairs; ++p)
        printf("%s GP%u -> %u us\n", servos[index[p]].name, servos[index[p]].gpio, us[p]);
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void serial_poll(void) {
    static char line[80];
    static size_t used;
    static bool overflow, previous_cr;
    // Bound serial work and never wait for input on the Bluetooth run loop.
    for (int budget = 0; budget < 32; ++budget) {
        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) break;
        if (c == '\r' || c == '\n') {
            if (c == '\n' && previous_cr) { previous_cr = false; continue; }
            previous_cr = c == '\r';
            putchar('\n');
            line[used] = '\0';
            if (overflow) puts("Line too long; ignored.");
            else command(line);
            used = 0;
            overflow = false;
            printf("> ");
            fflush(stdout);
        } else {
            previous_cr = false;
            if ((c == 8 || c == 127) && !overflow && used) {
                --used;
                printf("\b \b");
            } else if (c >= 32 && c <= 126 && !overflow) {
                if (used < sizeof(line) - 1) {
                    line[used++] = (char)toupper((unsigned char)c);
                    putchar(c);
                } else overflow = true;
            }
        }
    }
}
// ################## END AI-GENERATED CODE ##################


static void update_robot_face(void) {
    if (follow_mode == FOLLOW_ASLEEP || motion == SPLAY) {
        oled_face_set(FACE_SLEEP); // Preserve the sleeping face for actual sleep.
    }
    else if (motion == LIE) {
        oled_face_set(FACE_SAD);
    }
    else if ((motion == STAND || motion == HOLD) &&
             (int32_t)(now_ms() - wake_face_until) < 0) {
        oled_face_set(FACE_EXCITED);
    }
    else if (dab_active) {
        oled_face_set(FACE_DAB);
    }
    else if (motion == SCISSOR || motion == CRABRAVE) {
        oled_face_set(FACE_SATISFIED);
    }
    else if (motion == SNOWANGEL || motion == DRAGWALK) {
        oled_face_set(FACE_DROOLING);
    }
    else if (motion == DANCE) {
        oled_face_set(FACE_DANCE);
    }
    else if (motion == SLAP || motion == WAVE) {
        oled_face_set(FACE_EXCITED);
    }
    else if (motion >= FORWARD) {
        oled_face_set(FACE_WALK);
    }
    else if (controller == NULL && follow_mode != FOLLOW_ON) {
        oled_face_set(FACE_SAD);
    }
    else {
        oled_face_set(FACE_IDLE);
    }
    oled_face_update();
}

// Bluetooth callbacks, gait updates, and serial input all run on the same core.
// No locks or blocking walking loops are needed.
static btstack_timer_source_t app_timer;

// ################## BEGIN AI-GENERATED CODE ##################
static void app_tick(btstack_timer_source_t *timer) {
    serial_poll();
    motion_update();
    servo_startup_update();
    follow_update();
    update_robot_face();
    btstack_run_loop_set_timer(timer, 5);
    btstack_run_loop_add_timer(timer);
}
// ################## END AI-GENERATED CODE ##################


int main(void) {
    stdio_init_all();
    init_servos(); // No pulses until the user requests movement.
    oled_face_init();
    if (cyw43_arch_init()) {
        puts("Bluetooth radio initialization failed; reboot the Pico 2 W.");
        return 1;
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    puts("Sesame follower Pico 2 W. Type help for serial commands.");
    // Start asleep in the splay pose. Joints switch on one every 150 ms.
    read_reset_reason();
    printf("Last reset: %s.\n", reset_reason);
    // Reset diagnostics stay on USB serial; the OLED always shows its face.

    fall_asleep("power-on or reboot");
    uni_platform_set_custom(&xbox_platform);
    uni_init(0, NULL);
    // Listen to the BLE scan that Bluepad32 runs for controllers.
    link_hci_registration.callback = &link_packet_handler;
    hci_add_event_handler(&link_hci_registration);
    btstack_run_loop_set_timer_handler(&app_timer, app_tick);
    btstack_run_loop_set_timer(&app_timer, 5);
    btstack_run_loop_add_timer(&app_timer);
    btstack_run_loop_execute();
    return 0;
}

