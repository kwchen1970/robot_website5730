
#ifndef OLED_FACE_H
#define OLED_FACE_H
#include <stdint.h>

// ################## BEGIN AI-GENERATED CODE ##################
typedef enum { FACE_IDLE, FACE_WALK, FACE_SLEEP, FACE_DANCE, FACE_SAD, FACE_EXCITED, FACE_DAB, FACE_TIRED, FACE_CRAB, FACE_SATISFIED, FACE_DROOLING } face_t;
void oled_face_init(void);
void oled_face_set(face_t face);
void oled_face_update(void);
// Show up to three short lines of text (A-Z, 0-9, space - : .; 10 characters
// per line, lowercase is shown as uppercase) for ms milliseconds, then go back
// to the face. NULL skips a line.
void oled_face_message(const char *line1, const char *line2, const char *line3, uint32_t ms);
#endif
// ################## END AI-GENERATED CODE ##################
