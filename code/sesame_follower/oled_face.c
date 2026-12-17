
#include "oled_face.h"
#include "face_animations.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <string.h>
#include "motion_expressions.h"

// ################## BEGIN AI-GENERATED CODE ##################
#define OLED_ADDR 0x3C
static face_t current_face = FACE_SAD;
static bool ready, dirty = true;
static uint8_t frame, page = 8;
static uint32_t deadline;
static uint8_t buffer[1024];
static uint8_t message[1024];
static bool message_on, message_dirty;
static uint32_t message_until;

static bool write_packet(const uint8_t *p, size_t n) {
    return i2c_write_timeout_us(i2c1, OLED_ADDR, p, n, false, 5000) == (int)n;
}
// ################## END AI-GENERATED CODE ##################


// ################## BEGIN AI-GENERATED CODE ##################
void oled_face_init(void) {
    i2c_init(i2c1, 400000);
    gpio_set_function(14, GPIO_FUNC_I2C);
    gpio_set_function(15, GPIO_FUNC_I2C);
    gpio_pull_up(14); gpio_pull_up(15);
    sleep_ms(100);
    const uint8_t init[] = {0,0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0,0x40,0x8D,0x14,0x20,2,0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    ready = write_packet(init, sizeof(init));
}
// ################## END AI-GENERATED CODE ##################



void oled_face_set(face_t face) {
    if (face != current_face) { current_face = face; frame = 0; dirty = true; }
}



// ################## BEGIN AI-GENERATED CODE ##################
static const uint8_t *bitmap(uint8_t *count, uint32_t *duration) {
    switch (current_face) {
    case FACE_IDLE: *count=2; *duration=frame?160:3000; return anya_idle_frames[frame];
    case FACE_WALK: *count=4; *duration=140; return motion_expression(current_face,frame);
    case FACE_TIRED: *count=3; *duration=frame==2?160:500; return motion_expression(current_face,frame);
    case FACE_CRAB: *count=4; *duration=130; return motion_expression(current_face,frame);
    // Counts follow the actual renamed asset arrays, including the six-frame faces.
    case FACE_SAD: *count=sizeof(anya_sad_frames)/sizeof(anya_sad_frames[0]); *duration=180; return anya_sad_frames[frame];
    case FACE_SATISFIED: *count=sizeof(anya_satisfied_frames)/sizeof(anya_satisfied_frames[0]); *duration=200; return anya_satisfied_frames[frame];
    case FACE_DROOLING: *count=sizeof(anya_drooling_frames)/sizeof(anya_drooling_frames[0]); *duration=160; return anya_drooling_frames[frame];
    case FACE_SLEEP: *count=3; *duration=500; return anya_sleep_frames[frame];
    case FACE_DANCE: *count=sizeof(anya_dance_frames)/sizeof(anya_dance_frames[0]); *duration=150; return anya_dance_frames[frame];
    case FACE_EXCITED: *count=4; *duration=150; return motion_expression(current_face,frame);
    case FACE_DAB: *count=4; *duration=frame>=2?2000:frame==1?150:200; return anya_dab_frames[frame];
    default: *count=2; *duration=3000; return anya_idle_frames[0];
    }
}


// Classic 5x7 font, one byte per column, top pixel in bit 0.


static const uint8_t *glyph(char c) {
    static const uint8_t digits[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46},
        {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, {0x36,0x49,0x49,0x49,0x36},
        {0x06,0x49,0x49,0x29,0x1E},
    };
    static const uint8_t letters[26][5] = {
        {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
        {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
        {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00},
        {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
        {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
        {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F},
        {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
        {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43},
    };
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t colon[5] = {0x00,0x36,0x36,0x00,0x00};
    static const uint8_t dot[5] = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t space[5] = {0};
    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    if (c == '-') return dash;
    if (c == ':') return colon;
    if (c == '.') return dot;
    return space;
}
// ################## END AI-GENERATED CODE ##################


// Draws one line at double size (12 px per character), centred, top at y.

// ################## BEGIN AI-GENERATED CODE ##################
static void draw_line(const char *text, int y) {
    if (!text) return;
    int n = (int)strlen(text);
    if (n > 10) n = 10;
    int x = (128 - (n * 12 - 2)) / 2;
    for (int i = 0; i < n; ++i, x += 12) {
        const uint8_t *g = glyph(text[i]);
        for (int col = 0; col < 10; ++col)
            for (int row = 0; row < 14; ++row)
                if (g[col / 2] & (1u << (row / 2))) {
                    int py = y + row;
                    message[(py / 8) * 128 + x + col] |= (uint8_t)(1u << (py % 8));
                }
    }
}
// ################## END AI-GENERATED CODE ##################


void oled_face_message(const char *line1, const char *line2, const char *line3, uint32_t ms) {
    memset(message, 0, sizeof(message));
    draw_line(line1, 2);
    draw_line(line2, 25);
    draw_line(line3, 48);
    message_on = true;
    message_dirty = true;
    message_until = to_ms_since_boot(get_absolute_time()) + ms;
}




// ################## BEGIN AI-GENERATED CODE ##################
void oled_face_update(void) {
    if (!ready) return;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (page >= 8 && message_on) {
        if ((int32_t)(now - message_until) < 0) {
            if (!message_dirty) return;
            memcpy(buffer, message, sizeof(buffer));
            message_dirty = false;
            page = 0;
        } else {
            message_on = false;
            dirty = true; // Redraw the face.
        }
    }
    if (page >= 8) {
        uint8_t count; uint32_t duration;
        if (!dirty && (int32_t)(now-deadline)>=0) {
            bitmap(&count,&duration); frame=(frame+1)%count; dirty=true;
        }
        if (!dirty) return;
        const uint8_t *src=bitmap(&count,&duration);
        memcpy(buffer,src,sizeof(buffer));
        deadline=now+duration; dirty=false; page=0;
    }
    uint8_t cmd[]={0,(uint8_t)(0xB0|page),0,0x10};
    uint8_t packet[129]; packet[0]=0x40;
    memcpy(packet+1,buffer+128*page,128);
    if (write_packet(cmd,sizeof(cmd)) && write_packet(packet,sizeof(packet))) ++page;
    else ready=false;
}
// ################## END AI-GENERATED CODE ##################
