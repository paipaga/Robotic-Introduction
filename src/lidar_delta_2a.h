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

#ifndef lidar_delta_2a_H
#define lidar_delta_2a_H

#include "Arduino.h"

//#include <VectorXf.h>

/*enum trajectory_state_t {
  ts_set_theta = 110,
  ts_goto_xy,
  ts_follow_line,
  ts_follow_circle,
  ts_follow_track
};*/


#define LIDAR_BUFFER_SIZE 1024
class lidar_delta_2a_t
{
  public:
    uint8_t buffer[LIDAR_BUFFER_SIZE];
    int buffer_count; 

    // Frame protocol
    uint8_t header; // Should be 0xAA
    uint16_t frame_lenght; // first is the High Byte
    uint8_t protocol_version; // Zero
    uint8_t frame_type; // Should be 0x61
    uint8_t command; // 0xAD or 0xAE
    uint16_t parameter_lenght; // first is the High Byte

    uint16_t check_code; 
    lidar_delta_2a_t();
    

};


extern lidar_delta_2a_t lidar_delta_2a;

#endif // #define lidar_delta_2a_H

