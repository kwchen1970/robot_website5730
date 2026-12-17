#ifndef MOTION_EXPRESSIONS_H
#define MOTION_EXPRESSIONS_H
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "oled_face.h"

// ################## BEGIN AI-GENERATED CODE ##################
// Procedural 128x64 expressions; original idle, sleep and dab assets stay intact.
// This is a staging buffer: the OLED transfer buffer is never changed mid-page.
static uint8_t expression_pixels[1024];
static int expression_bob;

static void expression_pixel(int x, int y, bool on) {
    y += expression_bob;
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    uint8_t mask = (uint8_t)(1u << (y % 8));
    if (on) expression_pixels[x + (y / 8) * 128] |= mask;
    else expression_pixels[x + (y / 8) * 128] &= (uint8_t)~mask;
}
// ################## END AI-GENERATED CODE ##################


// ################## BEGIN AI-GENERATED CODE ##################
static void expression_line(int x0, int y0, int x1, int y1, bool on) {
    int dx=x1-x0, dy=y1-y0;
    int ax=dx<0?-dx:dx, ay=dy<0?-dy:dy, steps=ax>ay?ax:ay;
    if (!steps) { expression_pixel(x0,y0,on); return; }
    for (int i=0;i<=steps;++i) expression_pixel(x0+dx*i/steps,y0+dy*i/steps,on);
}

static void expression_ellipse(int cx, int cy, int rx, int ry, bool on) {
    for (int y=-ry;y<=ry;++y) for (int x=-rx;x<=rx;++x)
        if (x*x*ry*ry+y*y*rx*rx<=rx*rx*ry*ry) expression_pixel(cx+x,cy+y,on);
}

static void expression_stroke(int x0,int y0,int x1,int y1) {
    expression_line(x0,y0,x1,y1,true); expression_line(x0,y0+1,x1,y1+1,true);
}
// ################## END AI-GENERATED CODE ##################


// ################## BEGIN AI-GENERATED CODE ##################
static void expression_eye(int x,int y,int height) {
    expression_ellipse(x,y,9,height,true);
    if (height>=7) expression_ellipse(x+3,y-height/3,3,3,false);
}

static void expression_wink(int x,int y) {
    expression_stroke(x-9,y+3,x,y-1); expression_stroke(x,y-1,x+9,y+3);
}

static void expression_blush(void) {
    for (int i=0;i<3;++i) {
        expression_stroke(17+i*4,43,15+i*4,47);
        expression_stroke(103+i*4,43,101+i*4,47);
    }
}

static void expression_spark(int x,int y) {
    expression_line(x-3,y,x+3,y,true); expression_line(x,y-3,x,y+3,true);
}

static const uint8_t *motion_expression(face_t face, uint8_t frame) {
    memset(expression_pixels,0,sizeof(expression_pixels));
    expression_bob = frame%2 ? -1 : 0;
    expression_blush();
    if (face==FACE_SAD) {
        // Raised inner brows, drooping eyes, alternating tears and a frown.
        expression_eye(40,31,frame==2?1:10);
        expression_eye(88,31,frame==2?1:10);
        expression_stroke(29,19,47,13); expression_stroke(81,13,99,19);
        expression_stroke(55,54,64,50); expression_stroke(64,50,73,54);
        int drop=frame==1?5:0;
        expression_ellipse(31,43+drop,2,4,true);
        expression_ellipse(97,43+drop,2,4,true);
    } else if (face==FACE_TIRED) {
        expression_eye(40,34,frame==2?1:4); expression_eye(88,34,frame==2?1:4);
        expression_stroke(30,22,48,24); expression_stroke(80,24,98,22);
        for (int x=54;x<=74;++x) expression_pixel(x,51+((x/3+frame)%2),true);
        expression_ellipse(108,18+(frame%2)*3,2,4,true);
    } else if (face==FACE_EXCITED) {
        expression_eye(40,30,frame==3?1:12); expression_eye(88,30,frame==3?1:12);
        expression_stroke(30,13,48,11); expression_stroke(80,11,98,13);
        expression_ellipse(64,51,frame%2?5:4,frame%2?6:4,true);
        expression_ellipse(64,50,2,2,false);
        expression_spark(16,12); expression_spark(112,12);
    } else if (face==FACE_DANCE) {
        if (frame==0 || frame==3) expression_wink(40,30);
        else expression_eye(40,30,10);
        if (frame==2 || frame==3) expression_wink(88,30);
        else expression_eye(88,30,10);
        // Cheeky sideways mouth alternates with a little surprised O.
        if (frame%2) expression_ellipse(64,51,4,5,true);
        else {expression_stroke(57,50,64,53); expression_stroke(64,53,72,48);}
        expression_ellipse(14,15,3,2,true); expression_stroke(17,15,17,5);
        expression_stroke(17,5,22,7); expression_spark(112,10);
    } else { // FACE_WALK and FACE_CRAB: focused eyes, no permanent smile.
        int gaze=frame<2?-2:2;
        expression_eye(40+gaze,32,face==FACE_CRAB?6:8);
        expression_eye(88+gaze,32,face==FACE_CRAB?6:8);
        expression_stroke(29,19,49,25); expression_stroke(79,25,99,19);
        expression_stroke(57,51,71,51);
        if (face==FACE_CRAB) {
            // Tiny raised claws that bob with the beat.
            int y=12+(frame%2)*3;
            expression_stroke(10,y,16,y+4); expression_stroke(16,y+4,22,y);
            expression_stroke(106,y,112,y+4); expression_stroke(112,y+4,118,y);
            expression_stroke(16,y+4,16,y+9); expression_stroke(112,y+4,112,y+9);
        } else expression_ellipse(110,18+(frame%2)*2,2,3,true);
    }
    return expression_pixels;
}
// ################## END AI-GENERATED CODE ##################

#endif
