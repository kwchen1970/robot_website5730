
#ifndef OLED_FACE_H
#define OLED_FACE_H

// ################## BEGIN AI-GENERATED CODE ##################
typedef enum { FACE_IDLE, FACE_WALK, FACE_SLEEP, FACE_DANCE, FACE_SAD, FACE_EXCITED, FACE_DAB, FACE_TIRED, FACE_CRAB, FACE_SATISFIED, FACE_DROOLING } face_t;
void oled_face_init(void);
void oled_face_set(face_t face);
void oled_face_update(void);
#endif
// ################## END AI-GENERATED CODE ##################
