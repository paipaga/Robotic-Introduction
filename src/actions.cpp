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

#include "actions.h"
#include "htransf_2d.h"

action_t action;

float sqr(float x)
{
  return x * x;
}

float sign(float x)
{
  if (x > 0)
    return 1;
  else if (x < 0)
    return -1;
  else
    return 0;
}

float norm(float x, float y)
{
  return sqrt(x * x + y * y);
}

void normalize(float &x, float &y)
{
  float norm = sqrt(x * x + y * y);
  if (norm == 0)
    return;
  x = x / norm;
  y = y / norm;
}

float dist(float x0, float y0, float x1, float y1)
{
  return sqrt(sqr(x1 - x0) + sqr(y1 - y0));
}

// Normalize angle to the range of [-π, π]
float normalize_angle(float angle)
{
  if (angle >= 0)
  {
    angle = fmod(angle + PI, TWO_PI);
    return angle - PI;
  }
  else
  {
    angle = fmod(-angle + PI, TWO_PI);
    return -(angle - PI);
  }
}

float dif_angle(float a0, float a1)
{
  return normalize_angle(normalize_angle(a0) - normalize_angle(a1));
}

// CircularBuffer<float, MAX_W_SAMPLES> w_list;
float_list_t w_list;

CircularBuffer<segment_t, MAX_SEGMENTS> segment_list;

action_t::action_t()
{
  Pf.x = 1;
  Pf.y = 0;
  thetaf = PI / 2;

  e_theta_tresh = radians(2);

  C.x = 0;
  C.y = 0.5;
  Pi.x = 0;
  Pi.y = 0;
  v_nom = 0.15;
  radius = C.distance(Pi); //  dist(C.x, C.y, xi, yi);
  alpha = 4;
  ktrack = -0.1;
  wz = 4;
  w0 = 4;
}

void action_t::prepare(void)
{
  e_xy = dist(Pf.x, Pf.y, robot.xe, robot.ye);

  update_mean_abs_w();
  update_filt_w();
}

void action_t::update_filt_w(void)
{
  robot.filt_w = robot.zpole_filt * robot.filt_w + (1 - robot.zpole_filt) * (robot.dtheta / robot.dt);
}

void action_t::update_mean_abs_w(void)
{
  // Insert dheta in the circular buffer
  w_list.push(robot.dtheta / robot.dt);

  robot.prev_mean_abs_w = robot.mean_abs_w;
  // Average last N absolute angular speeds
  int i;
  int n = w_list.size();
  robot.mean_abs_w = 0;
  for (i = 0; i < n; i++)
  {
    robot.mean_abs_w += abs(w_list[i]);
  }
  if (n != 0)
    robot.mean_abs_w = (robot.mean_abs_w / n);
}

void action_t::set_theta(void)
{
  robot.v_req = 0;
  e_theta = dif_angle(thetaf, robot.thetae);
  if (fabs(e_theta) < e_theta_tresh)
    e_theta = 0;
  robot.w_req = ktheta * e_theta;
}

void action_t::goto_xy(float xf, float yf)
{
  robot.w_req = v_nom;
  robot.v_req = 0;
}

void action_t::follow_line(void)
{
  robot.v_req = v_nom;
  robot.w_req = 0;
}

void action_t::follow_circle(void)
{
  robot.v_req = v_nom;
  robot.w_req = v_nom / radius;
}

float top_hat_squared(float w, float wz)
{
  float v = -(w - wz) * (w + wz) / sqr(wz);
  if (v < 0)
    v = 0;

  return v;
}

void action_t::follow_track(void)
{
  // Important variables

  // robot.IRLine.found_center: boolean to indicate that the lline sensor has seen the track
  // if it is false the robot sensors are only seing white

  // robot.IRLine.pos_center: the estimated distance (in mm) from the center of the track to the center of the sensor
  // is is only valid if robot.IRLine.found_center is true

  // ktrack: a gain that you can use to calculate the desired angular speed
  // w0 is the absolute angular speed when the track is lost

  // v_nom: the desired linear speed

  // You must set the values of:
  // robot.w_req: the desired angular speed in rad/s
  // robot.v_req: the desired linear speed in m/s (max value ~ 0.4 m/s)

  if (robot.IRLine.found_center)
  {
    // w proportional to the line position
    robot.v_req = v_nom;
    robot.w_req = ktrack * robot.IRLine.pos_center;
  }
  else
  {
    // Stop and rotate to find the line again
    // (w_req still holds the last value, so it keeps turning to the same side)
    robot.v_req = 0;
    robot.w_req = w0 * sign(robot.w_req);
  }
}

void action_t::follow_track_digital(void)
{
}

void action_t::follow_track_right(void)
{
}

void action_t::follow_track_left(void)
{
}

//-------------------------------------------------------
// segment_t

segment_t::segment_t()
{
  Pi.set(0, 0);
  Pf.set(1, 0);
  refresh();
}

segment_t::segment_t(Vec2f thePi, Vec2f thePf)
{
  Pi = thePi;
  Pf = thePf;
  refresh();
}

void segment_t::refresh()
{
  angle = atan2(Pf.y - Pi.y, Pf.x - Pi.x);
  dist = Pi.distance(Pf);
}

void segment_t::set_points(float xi, float yi, float xf, float yf)
{
  Pi.set(xi, yi);
  Pf.set(xf, yf);
  refresh();
}

void fill_track_segment_list(void)
{
  // Fill Segments list
  segment_t Seg;

  // First segment (index 0)
  Seg.set_points(-0.16, -0.15,
                 0.16, -0.15);
  segment_list.push(Seg);

  // For the vertical segments only x is used in the correction;
  // their y values just set the direction (and so the angle)

  // Second segment (index 1): right side, going up (theta = +90º)
  Seg.set_points(0.235, -0.075,
                 0.235, 0.10);
  segment_list.push(Seg);

  // Third segment (index 2): top, going left (theta = 180º)
  Seg.set_points(0.16, 0.15,
                 -0.16, 0.15);
  segment_list.push(Seg);

  // Fourth segment (index 3): left side, going down (theta = -90º)
  Seg.set_points(-0.235, 0.10,
                 -0.235, -0.075);
  segment_list.push(Seg);
}

void track_localization(robot_t &robot, float_list_t &w_list)
{
  robot.led = 0; // LED off
  robot.align_index = -1;
  // Only try an update if mean |W| is bellow a certain treshold and its value is decreasing
  if (robot.mean_abs_w < robot.mean_abs_w_tresh && robot.mean_abs_w < robot.prev_mean_abs_w)
  {
    int i;
    // For all listed track segments
    for (i = 0; i < segment_list.size(); i++)
    {
      segment_t seg = segment_list[i];

      // Find segment where the robot angle matches the segment angle
      if (abs(dif_angle(normalize_angle(robot.thetae), seg.angle)) < robot.align_angle_tresh)
      {

        if (true)
        { // Put here aditional tests but they are not necessary for this case...
          robot.led = 1;
          // Update the angle and the position
          robot.align_index = i;
          robot.thetae = seg.angle;

          // you can do different updates for each segment
          // Only the coordinate across the segment is known;
          // the one along the segment is kept from the odometry
          if (robot.align_index == 0)
          { // Bottom: y = Y1
            robot.ye = seg.Pi.y;
          }
          else if (robot.align_index == 1)
          { // Right side: x = X2
            robot.xe = seg.Pi.x;
          }
          else if (robot.align_index == 2)
          { // Top: y is known
            robot.ye = seg.Pi.y;
          }
          else if (robot.align_index == 3)
          {
            // Left side: x = -X2
            robot.xe = seg.Pi.x;
          }
          break; // We found the segment, it is done!
        }
      }
    }
  }
}
