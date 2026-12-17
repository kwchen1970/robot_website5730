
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
/
static bool write_packet(const uint8_t *p, size_t n) {
    return i2c_write_timeout_us(i2c1, OLED_ADDR, p, n, false, 5000) == (int)n;
}

void oled_face_init(void) {
    i2c_init(i2c1, 400000);
    gpio_set_function(14, GPIO_FUNC_I2C);
    gpio_set_function(15, GPIO_FUNC_I2C);
    gpio_pull_up(14); gpio_pull_up(15);
    sleep_ms(100);
    const uint8_t init[] = {0,0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0,0x40,0x8D,0x14,0x20,2,0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6,0xAF};
    ready = write_packet(init, sizeof(init));
}

void oled_face_set(face_t face) {
    if (face != current_face) { current_face = face; frame = 0; dirty = true; }
}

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

void oled_face_update(void) {
    if (!ready) return;
    uint32_t now = to_ms_since_boot(get_absolute_time());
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
