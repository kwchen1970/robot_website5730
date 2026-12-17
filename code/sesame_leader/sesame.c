/*
 * Sesame eight-servo manual control and supplied Sesame gait: Pico 2 W + Xbox / Sony DualSense Bluetooth control.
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
 * Pico GND (e.g. header pin 3). Do not power exzight servos from Pico 3V3.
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

// ################## BEGIN AI-GENERATED CODE ##################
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
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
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
// ################## END AI-GENERATED CODE ##################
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

static int dance_step; // Shared by the dance and slap sequences.

typedef enum {
    HOLD,
    STAND,
    LIE,
    DANCE,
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
static bool follower_sleep_requested; // Latched until an explicit slap wakes it.
// ################## END AI-GENERATED CODE ##################

// ################## BEGIN AI-GENERATED CODE ##################
static void stop_motion(void) {
    motion = HOLD;
    // Disabled joints must not wake up after STOP, disconnect, or manual takeover.
    dab_active = false;
    memset(pending_pulse, 0, sizeof(pending_pulse));
}
// ################## END AI-GENERATED CODE ##################


// Serial commands and B / Circle require neutral before the stick can take control again.

// ################## BEGIN AI-GENERATED CODE ##################
static void controller_release(void) {
    controller_armed = false;
    stick_motion = HOLD;
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static uint angle_pulse(int index, int angle) {
    return servos[index].min_us +
        ((uint)angle * (servos[index].max_us - servos[index].min_us) + 90u) / 180u;
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void apply_frame(const int angles[SERVO_COUNT]) {
    for (int i = 0; i < SERVO_COUNT; ++i) {
        if (angles[i] < 0) continue;
        target[i] = angle_pulse(i, angles[i]);
        set_pulse(&servos[i], target[i]);
    }
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void start_motion(motion_t requested) {
    if (requested == SLAP) follower_sleep_requested = false;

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
        else if (motion == DANCE) {
            angle = dance_start_angles[i];
        }
        else if (motion >= SCISSOR && motion <= CRABRAVE) {
            angle = custom_sequences[motion - SCISSOR].entry[i];
        }
        else if (motion == SLAP) {
            angle = slap_start_angles[i];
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
// ################## END AI-GENERATED CODE ##################
 
// Bluepad32 normalizes stick axes to approximately -512..511.
// Up is negative Y. A 20% dead zone avoids movement from stick drift.
#define STICK_DEADZONE 100


// ################## BEGIN AI-GENERATED CODE ##################
static motion_t joystick_motion(int32_t x, int32_t y) {
    int32_t ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    if (ax <= STICK_DEADZONE && ay <= STICK_DEADZONE) return HOLD;
    if (ay >= ax) return y < 0 ? FORWARD : BACKWARD;
    return x < 0 ? LEFT : RIGHT;
}
// ################## END AI-GENERATED CODE ##################
// ################## BEGIN AI-GENERATED CODE ##################
// ---- Broadcast the current move to the follower (see sesame_link.h) ----
static uint8_t link_adv[LINK_ADV_LEN]; // BTstack keeps this pointer.
static link_packet_t link_sent;
static bool link_advertising;
// ################## END AI-GENERATED CODE ##################

// ################## BEGIN AI-GENERATED CODE ##################
static link_move_t link_move(void) {
    if (follower_sleep_requested) return LINK_SLEEP;

    switch (motion) {
        case STAND:    return LINK_STAND;
        case LIE:      return LINK_LIE;
        case DANCE:    return LINK_DANCE;
        case SLAP:     return LINK_SLAP;
        case SCISSOR:   return LINK_SCISSOR;
        case DRAGWALK:  return LINK_DRAGWALK;
        case SNOWANGEL: return LINK_SNOWANGEL;
        case CRABRAVE:  return LINK_CRABRAVE;

        case FORWARD:  return LINK_FORWARD;
        case BACKWARD: return LINK_BACKWARD;
        case LEFT:     return LINK_LEFT;
        case RIGHT:    return LINK_RIGHT;
        default:       return LINK_HOLD;
    }
}
// ################## END AI-GENERATED CODE ##################


// Called every app tick; only touches the radio when something changed.

// ################## BEGIN AI-GENERATED CODE ##################
static void link_broadcast_update(void) {
    if (!link_advertising) return;
    link_packet_t now = {link_move(), dab_active, frame_delay_ms};
    if (now.move == link_sent.move && now.dab == link_sent.dab &&
        now.frame_ms == link_sent.frame_ms)
        return;
    link_sent = now;
    link_encode(link_adv, &now);
    gap_advertisements_set_data(LINK_ADV_LEN, link_adv);
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void link_broadcast_start(void) {
    // Bluepad32's own BLE config service would replace our advertising data.
    if (uni_bt_service_is_enabled()) uni_bt_service_set_enabled(false);
    bd_addr_t no_peer = {0};
    // 100 ms interval (160 x 0.625 ms), non-connectable, all three channels.
    gap_advertisements_set_params(0x00A0, 0x00A0, 0x03, 0, no_peer, 0x07, 0x00);
    link_advertising = true;
    link_sent.move = LINK_MOVE_COUNT; // Force the first update.
    link_broadcast_update();
    gap_advertisements_enable(true);
    puts("Broadcasting moves to the follower.");
}
// ################## END AI-GENERATED CODE ##################



static void bluetooth_ready(void) {
    link_broadcast_start();
    uni_hid_device_set_allowed_types(UNI_HID_DEVICE_TYPE_GAMEPAD);
    // Keep stored pairing keys across boots; do not erase them here.
    uni_bt_start_scanning_and_autoconnect_unsafe();
    puts("Bluetooth ready. Pair Xbox (Pair button) or DualSense (Create + PS).");
}




// ################## BEGIN AI-GENERATED CODE ##################
static uni_error_t controller_ready(uni_hid_device_t *d) {
    bool supported = d->controller_type == CONTROLLER_TYPE_PS5Controller ||
                     d->controller_type == CONTROLLER_TYPE_XBoxOneController;
    if (controller || uni_hid_device_is_virtual_device(d) || !supported)
        return UNI_ERROR_INVALID_CONTROLLER;
    controller = d;
    previous_buttons = 0;
    previous_dpad = 0;

    controller_release();
    // Stop looking for more controllers (only one is used). The search keeps
    // the radio busy and starves the broadcast to the follower.
    uni_bt_stop_scanning_unsafe();
    // A connection must not resume an old serial or walking command.
    stop_motion();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    printf("%s connected. Center the left stick, then push it to walk.\n",
           d->controller_type == CONTROLLER_TYPE_PS5Controller ? "DualSense" : "Xbox");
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
    stop_motion();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    puts("Controller disconnected; motion stopped. Scanning for reconnect.");
    uni_bt_start_scanning_and_autoconnect_unsafe();
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void controller_data(uni_hid_device_t *d,
                            uni_controller_t *ctl) {

    if (d != controller ||
        ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD)
        return;

    // Bluepad32 DS5 mapping: A=Cross, B=Circle, X=Square, Y=Triangle,
    // SHOULDER_R=R1. Keep Xbox-style bit names only at this library boundary.
    const uni_gamepad_t *gp = &ctl->gamepad;

    bool square_pressed = (gp->buttons & BUTTON_X) &&
                     !(previous_buttons & BUTTON_X);


    bool triangle_pressed = (gp->buttons & BUTTON_Y) &&
                     !(previous_buttons & BUTTON_Y);

    bool cross_pressed = (gp->buttons & BUTTON_A) &&
                     !(previous_buttons & BUTTON_A);


    bool r1_pressed = (gp->buttons & BUTTON_SHOULDER_R) &&
                  !(previous_buttons & BUTTON_SHOULDER_R);

    bool l1_pressed = (gp->buttons & BUTTON_SHOULDER_L) &&
                  !(previous_buttons & BUTTON_SHOULDER_L);

    uint8_t dpad_pressed = gp->dpad & (uint8_t)~previous_dpad;
    previous_dpad = gp->dpad;
    bool sleep_pressed = (gp->buttons & BUTTON_THUMB_R) &&
                         !(previous_buttons & BUTTON_THUMB_R);
    previous_buttons = gp->buttons;

    motion_t requested = joystick_motion(
        gp->axis_x, gp->axis_y
    );

    // B / Circle always has priority.
    if (gp->buttons & BUTTON_B) {
        if (motion != HOLD)
            puts("B / Circle: stopped. Center stick to resume.");

        stop_motion();
        controller_release();
        return;
    }

    if (sleep_pressed) {
        follower_sleep_requested = true;
        puts("Right stick clicked: follower sleeps. LB / L1 slap wakes it.");
        return;
    }
    if (!controller_armed) {
        if (requested == HOLD)
            controller_armed = true;

        return;
    }

    // Previously unused D-pad directions. Existing button mappings are intact.
    if (dpad_pressed & (DPAD_UP | DPAD_LEFT | DPAD_RIGHT | DPAD_DOWN)) {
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

    if (r1_pressed && requested == HOLD &&
        (motion == HOLD || motion == STAND)) {

        dab_active = !dab_active;

        if (dab_active) {
            puts("RB / R1: Anya dabbing!");
        }
        else {
            puts("RB / R1: Dab cancelled.");
        }

        return;
    }

    // LB / L1: slap (wakes a sleeping follower that is close enough).
    if (l1_pressed) {
        start_motion(motion == SLAP && !follower_sleep_requested ? STAND : SLAP);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }


    // Y / Triangle: start dancing or return to stand.
    if (triangle_pressed) {
        start_motion(motion == DANCE ? STAND : DANCE);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }

    // A / Cross: return to standing.
    if (cross_pressed) {
        start_motion(STAND);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }


    // X / Square: toggle between lying down and standing.
    if (square_pressed) {
        start_motion(motion == LIE ? STAND : LIE);

        stick_motion = HOLD;
        controller_armed = requested == HOLD;

        return;
    }


    if (gp->buttons & (BUTTON_X | BUTTON_Y | BUTTON_A))
        return;


    if (requested == stick_motion)
        return;

    stick_motion = requested;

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
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void controller_connected(uni_hid_device_t *d) {
    (void)d; // Wait for controller_ready before accepting input.
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void controller_event(uni_platform_oob_event_t event, void *data) {
    if (event == UNI_PLATFORM_OOB_GAMEPAD_SYSTEM_BUTTON && data == controller) {
        stop_motion();
        controller_release();
        puts("Xbox / PS button: stopped. Center stick to resume.");
    }
}
// ################## END AI-GENERATED CODE ##################
// ################## BEGIN AI-GENERATED CODE ##################
static struct uni_platform gamepad_platform = {
    .name = "Sesame Gamepad",
    .init = bluetooth_init,
    .on_init_complete = bluetooth_ready,
    .on_device_connected = controller_connected,
    .on_device_ready = controller_ready,
    .on_device_disconnected = controller_disconnected,
    .on_controller_data = controller_data,
    .on_oob_event = controller_event,
};
// ################## END AI-GENERATED CODE ##################

// ################## BEGIN AI-GENERATED CODE ##################
static void motion_update(void) {
    uint32_t now = (uint32_t)to_ms_since_boot(get_absolute_time());
    if ((int32_t)(now - next_tick) < 0) return;
    next_tick = now + TICK_MS;
    if (motion == HOLD) return;

    if (motion >= SCISSOR && motion <= CRABRAVE && custom_step >= 0) {
        custom_update(now);
        return;
    }

    if ((motion == DANCE || motion == SLAP) && dance_step >= 0) {
        bool slap = motion == SLAP;

        // Wait until the next frame is due.
        if ((int32_t)(now - next_frame) < 0)
            return;

        // Fixed number of cycles, two frames per cycle.
        if (dance_step >= (slap ? SLAP_CYCLES : DANCE_CYCLES) * 2) {
            start_motion(STAND);
            puts(slap ? "Slap complete!" : "Dance complete!");
            return;
        }

        // Alternate between frame 0 and frame 1.
        apply_frame(slap ? slap_frames[dance_step % 2]
                         : dance_frames[dance_step % 2]);

        dance_step++;

        next_frame = now + (slap ? SLAP_FRAME_MS : DANCE_FRAME_MS);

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

    if ((motion == DANCE || motion == SLAP) && settled && dance_step == -1) {
        dance_step = 0;
        next_frame = now + (motion == SLAP ? SLAP_FRAME_MS : DANCE_FRAME_MS);
        return;
    }
    if (motion >= FORWARD && settled && (int32_t)(now - next_frame) >= 0) {
        gait_step = 0;
        next_frame = now; // Preparation on the next tick, then source phase order.
    }
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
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
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static void help(void) {
    puts("Commands (press Enter):\n"
         "  forward / backward / left / right  continuous Sesame sequence\n"
         "  pair        forget Bluetooth bonds and scan again\n"
         "  frame 250   phase delay in ms (80..2000); smaller is faster\n"
         "  stop        freeze current commanded pose, keep holding torque\n"
         "  stand       move gradually to supplied standing pose\n"
         "  lie         move gradually to legs-out pose\n"
         "  scissor / dragwalk / snowangel  five-cycle custom motions\n"
         "D-pad Up: scissor. Left: drag walk. Right: snow angel.\n"
         "D-pad Down / crabrave: eight-cycle Crab Rave dance.\n"
         "Press the same direction again to cancel; B / Circle freezes.\n"
         "  slap        swat with the front-right leg (wakes the follower)\n"
         "  R1 90       nominal angle 0..180; also L1..L4, R1..R4\n"
         "  00 90       same, using schematic ID 00..07\n"
         "  us R1 1500  pulse width, within that servo's configured limits\n"
         "  L1 90 L3 45         move several servos together (up to all 8)\n"
         "  us L1 1500 L3 1600  same, using pulse widths\n"
         "  off R1      stop pulses for one servo\n"
         "  off         stop pulses for all eight servos\n"
         "  status      show wiring, limits and current pulse widths\n"
         "  help        show commands\n"
         "Left stick (Xbox or DualSense): up/down/left/right. Center returns to stand.\n"
         "X / Square: toggle lie/stand. Moving stick stands up, then walks.\n"
         "Y / Triangle: dance / cancel dance.\n"
         "A / Cross: return to stand.\n"
         "RB / R1: toggle Anya dabbing.\n"
         "Right-stick click (R3): put the follower to sleep; leader keeps moving.\n"
         "LB / L1: slap; wakes a sleeping follower that is close by.\n"
         "B / Circle: freeze current pose immediately.\n"
         "Xbox / PS button: freeze current pose.\n"
         "Starts with pulses OFF; enables one joint every 150 ms.\n"
         "Test one supported joint at a time.");
}
// ################## END AI-GENERATED CODE ##################



// ################## BEGIN AI-GENERATED CODE ##################
static int servo_index(const char *name) {
    for (int i = 0; i < SERVO_COUNT; ++i)
        if (!strcmp(name, servos[i].name)) return i;
    // Only accept the eight exact diagram IDs, not partially parsed numbers.
    if (strlen(name) == 2 && name[0] == '0' && name[1] >= '0' && name[1] <= '7')
        return name[1] - '0';
    return -1;
}
// ################## END AI-GENERATED CODE ##################
// ################## BEGIN AI-GENERATED CODE ##################
// Longest command: US plus a name and number for all eight servos.
#define MAX_ARGS (1 + 2 * SERVO_COUNT)
// ################## END AI-GENERATED CODE ##################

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
        uni_bt_start_scanning_and_autoconnect_unsafe();
        puts("All pairing keys cleared. Hold Xbox Pair or DualSense Create + PS.");
        return;
    }
    if (count == 1 && !strcmp(args[0], "HELP")) { help(); return; }
    if (count == 1) {
        if (!strcmp(args[0], "STOP")) {
            controller_release();
            stop_motion();
            puts("Stopped; holding current commanded pose.");
            return;
        }

        const char *names[] = {
            "STAND", "LIE", "DANCE", "SLAP", "SCISSOR", "DRAGWALK", "SNOWANGEL", "CRABRAVE", "FORWARD",
            "BACKWARD", "LEFT", "RIGHT"
        };

        for (int m = 0; m < (int)(sizeof(names) / sizeof(names[0])); ++m)
            if (!strcmp(args[0], names[m])) {
                controller_release();
                start_motion((motion_t)(STAND + m));
                return;
            }
    }
    if (count == 1 && !strcmp(args[0], "STATUS")) {
        const char *name = !controller ? "not connected" :
            controller->controller_type == CONTROLLER_TYPE_PS5Controller ? "DualSense" : "Xbox";
        printf("Controller: %s, stick: %s\n", name,
               controller_armed ? "ready" : "center to enable");
        printf("Motion: %s, phase delay: %u ms\n", motion_names[motion], frame_delay_ms);
        for (int i = 0; i < SERVO_COUNT; ++i)
            printf("%02d %s GP%u: %u us (0=off), queued %u us, limits %u..%u us\n",
                   i, servos[i].name, servos[i].gpio, servos[i].pulse_us, pending_pulse[i],
                   servos[i].min_us, servos[i].max_us);
        return;
    }
    if (!strcmp(args[0], "OFF") && count <= 2) {
        int index = count == 2 ? servo_index(args[1]) : -1;
        if (count == 2 && index < 0) { puts("Unknown servo."); return; }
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



// ################## BEGIN AI-GENERATED CODE ##################
static void update_robot_face(void) {
    if (motion == LIE) {
        oled_face_set(FACE_SAD); // Lying down is not the same as sleeping.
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
    else if (motion == SLAP) {
        oled_face_set(FACE_EXCITED);
    }
    else if (motion >= FORWARD) {
        oled_face_set(FACE_WALK);
    }
    else if (controller == NULL) {
        oled_face_set(FACE_SAD);
    }
    else {
        oled_face_set(FACE_IDLE);
    }
    oled_face_update();
}
// ################## END AI-GENERATED CODE ##################

// Bluetooth callbacks, gait updates, and serial input all run on the same core.
// No locks or blocking walking loops are needed.
static btstack_timer_source_t app_timer;


static void app_tick(btstack_timer_source_t *timer) {
    serial_poll();
    motion_update();
    servo_startup_update();
    update_robot_face();
    link_broadcast_update();
    btstack_run_loop_set_timer(timer, 5);
    btstack_run_loop_add_timer(timer);
}




int main(void) {
    stdio_init_all();
    init_servos(); // No pulses until the user requests movement.
    oled_face_init();
    if (cyw43_arch_init()) {
        puts("Bluetooth radio initialization failed; reboot the Pico W / Pico 2 W.");
        return 1;
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    puts("Sesame leader Pico 2 W: Xbox / DualSense left-stick control. Type help for serial commands.");
    uni_platform_set_custom(&gamepad_platform);
    uni_init(0, NULL);
    btstack_run_loop_set_timer_handler(&app_timer, app_tick);
    btstack_run_loop_set_timer(&app_timer, 5);
    btstack_run_loop_add_timer(&app_timer);
    btstack_run_loop_execute();
    return 0;
}

    