/* Copyright (c) 2025  Paulo Costa
   All rights reserved.

   Redistribution and use in source and binary forms, with or without
   modification, are permitted provided that the following conditions are met:

   * Redistributions of source code must retain the above copyright
     notice, this list of conditions and the following disclaimer.
   * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in
     the documentation and/or other materials provided with the
     distribution.
   * Neither the name of the copyright holders nor the names of
     contributors may be used to endorse or promote products derived
     from this software without specific prior written permission.

  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
  POSSIBILITY OF SUCH DAMAGE. */
  
#ifndef actions_H
#define actions_H

#include "Arduino.h"
#include "robot.h"
#include <VectorXf.h>
#include <CircularBuffer.hpp>


class action_t
{
  public:
    Vec2f Pi;
    Vec2f Pf;
    float thetaf;
    float v_nom;
    Vec2f C;
    float alpha, radius;

    float e_xy, e_theta;
    float e_xy_tresh, e_theta_tresh;
    float ktheta, kn;
    float ktrack, wz;
    float w0;
    
    action_t();

    void prepare(void);

    void set_theta(void);
    void goto_xy(float xf, float yf);
    void follow_line(void);
    void follow_circle(void);
    void follow_track(void);
    void follow_track_digital(void);
    
    void follow_track_right(void);
    void follow_track_left(void);

    void update_mean_abs_w(void);
    void update_filt_w(void);
};

float sqr(float x);
float sign(float x);
float norm(float x, float y);
void normalize(float& x, float& y);

float dist(float x0, float y0, float x1, float y1);
float normalize_angle(float ang);
float dif_angle(float a0, float a1);

extern action_t action;

#define MAX_SEGMENTS 16

class segment_t{
  public:
    Vec2f Pi;
    Vec2f Pf;
    double angle, dist;
    segment_t();
    segment_t(Vec2f thePi, Vec2f thePf);

    void refresh(void);
    void set_points(float xi, float yi, float xf, float yf);
};

extern CircularBuffer<segment_t, MAX_SEGMENTS> segment_list;

#define MAX_W_SAMPLES 16

typedef CircularBuffer<float, MAX_W_SAMPLES> float_list_t;
extern float_list_t w_list;

void fill_track_segment_list(void);
void track_localization(robot_t& robot, float_list_t& w_list);


#endif // actions_H
