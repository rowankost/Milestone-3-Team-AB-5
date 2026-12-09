/* TME 441 Fall 2026
- Milestone 1: Differential drive
*
- Follow a pre-programmed trajectory using PID motor control.
*
- @authors Muhammed Salehi, Rowan Kost, Kamran Shirbacheh, Mac Jones
- @team AB Team #5
*/

int dia_wheel = 8.0;  // Wheel diameter [cm]
float pi = 3.14159;
float circ_wheel = pi * dia_wheel;          // Distance wheel will travel after one rotation of the motor.
float gear_ratio = 34.014;                  // Gear ratio of the motor
float ticks_per_cm = 1632.67 / circ_wheel;  // Ticks per cm of output shaft
int Maxspeed = 1500;
int Rot_Maxspeed = 1000;  // Max speed of the robot
int Twice_Maxspeed = 2 * Maxspeed;
int Twice_Rot_Maxspeed = 2 * Rot_Maxspeed;  // max speed total

long ticks_l = enc_l.read();
long ticks_r = enc_r.read();
int distance_cm;         // Entered distance to travel [cm]
float track_width = 16;  // Distance between the centers of the two wheels [cm]

// Code to drive in a box
// int main() {
//   init();
//   Serial.begin(9600);
//   initMotors();  // Configure motor pins for output
//   for (int i = 0; i < 5; i++) {
//     driveDistance(100);
//     delay(1000);
//     driveDistance(-100);
//     delay(1000);
//   }
// }


/* Complete and document the function definitions below. */
void driveDistance(int distance_cm) {
  long ticks_to_travel = 2 * (distance_cm * ticks_per_cm);  // The number of ticks needed to travel the distance specified.
  long init_ticks_travelled = enc_l.read() + enc_r.read();
  resetPID();

  while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < abs(ticks_to_travel)) {
    if (distance_cm < 0) {  // Going in reverse
      // Accelerating
      int lspeed = 0;
      int rspeed = 0;
      while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < (0.15 * abs(ticks_to_travel))) {
        updatePID(lspeed, rspeed, true);
        //Serial.print(lspeed);
        //Serial.println(rspeed);
        lspeed = lspeed - 25;
        rspeed = rspeed - 25;
        if (abs(lspeed + rspeed) > Twice_Maxspeed) {
          lspeed = -Maxspeed;
          rspeed = -Maxspeed;
        }
        delay(10);
      }
      // Cruising
      while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < (0.85 * abs(ticks_to_travel))) {
        updatePID(-Maxspeed, -Maxspeed, true);
        delay(10);
      }
      // Decelerating
      lspeed = -Maxspeed;
      rspeed = -Maxspeed;
      while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < abs(ticks_to_travel)) {
        updatePID(lspeed, rspeed, true);
        //Serial.print(lspeed);
        //Serial.println(rspeed);
        lspeed = lspeed + 28;  // Add 28 to bring negative speed up toward zero
        rspeed = rspeed + 28;
        if (lspeed > -250) lspeed = -250;  //flat increase in speed until distance is reached
        if (rspeed > -250) rspeed = -250;
        delay(10);
      }
    } else {  // Going forward
      // Accelerating
      int lspeed = 0;
      int rspeed = 0;
      while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < (0.15 * abs(ticks_to_travel))) {
        updatePID(lspeed, rspeed, true);
        //Serial.print(lspeed);
        //Serial.println(rspeed);
        lspeed = lspeed + 25;
        rspeed = rspeed + 25;
        if (lspeed + rspeed > Twice_Maxspeed) {
          lspeed = Maxspeed;
          rspeed = Maxspeed;
        }
        delay(10);
      }
      // Cruising
      while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < (0.85 * abs(ticks_to_travel))) {
        updatePID(Maxspeed, Maxspeed, true);  // Turns on both motors at same speed
        delay(10);
      }
      // Decelerating
      lspeed = Maxspeed;
      rspeed = Maxspeed;
      int decel_steps = 0;
      while (abs((enc_l.read() + enc_r.read()) - init_ticks_travelled) < abs(ticks_to_travel)) {
        updatePID(lspeed, rspeed, true);
        //Serial.print(lspeed);
        //Serial.println(rspeed);
        lspeed = lspeed - 28;
        rspeed = rspeed - 28;
        if (lspeed < 500) lspeed = 500;  //flat increase in speed until distance is reached
        if (rspeed < 500) rspeed = 500;
        delay(10);
      }
    }
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
}

/* rotate the robot in place.
*
- @param angle_deg Angle to turn [degrees].
*/
void rotateCCW(int angle_deg) {  // Pos angle is CCW turn, Neg angle is CW turn
  float arc_cm = (abs(angle_deg) / 360.0) * pi * track_width;
  long ticks_to_turn = 2 * arc_cm * ticks_per_cm;
  long init_ticks_travelled = enc_l.read() - enc_r.read();

  resetPID();

  while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < abs(ticks_to_turn)) {
    if (angle_deg < 0) {  // CW Turn
      int lspeed = 0;
      int rspeed = 0;
      // Accelerating
      while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < (0.15 * abs(ticks_to_turn))) {
        updatePID(lspeed, rspeed, true);
        lspeed = lspeed + 10;
        rspeed = rspeed - 10;
        if (abs(lspeed) + abs(rspeed) > Twice_Rot_Maxspeed) {
          lspeed = Rot_Maxspeed;
          rspeed = -Rot_Maxspeed;
        }
        delay(10);
      }
      // Cruising
      while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < (0.85 * abs(ticks_to_turn))) {
        updatePID(Rot_Maxspeed, -Rot_Maxspeed, true);
        delay(10);
      }
      // Decelerating
      lspeed = Rot_Maxspeed;
      rspeed = -Rot_Maxspeed;
      while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < abs(ticks_to_turn)) {
        updatePID(lspeed, rspeed, true);
        lspeed = lspeed - 10;
        rspeed = rspeed + 10;
        if (lspeed < 1) lspeed = 1;
        if (rspeed > -1) rspeed = -1;
        delay(10);
      }

    } else {  // CCW Turn
      int lspeed = 0;
      int rspeed = 0;
      // Accelerating
      while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < (0.15 * abs(ticks_to_turn))) {
        updatePID(lspeed, rspeed, true);
        lspeed = lspeed - 10;
        rspeed = rspeed + 10;
        if (abs(lspeed) + abs(rspeed) > Twice_Rot_Maxspeed) {
          lspeed = -Rot_Maxspeed;
          rspeed = Rot_Maxspeed;
        }
        delay(10);
      }
      // Cruising
      while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < (0.85 * abs(ticks_to_turn))) {
        updatePID(-Rot_Maxspeed, Rot_Maxspeed, true);
        delay(10);
      }
      // Decelerating
      lspeed = -Rot_Maxspeed;
      rspeed = Rot_Maxspeed;
      while (abs((enc_l.read() - enc_r.read()) - init_ticks_travelled) < abs(ticks_to_turn)) {
        updatePID(lspeed, rspeed, true);
        lspeed = lspeed + 10;
        rspeed = rspeed - 10;
        if (lspeed > -1) lspeed = -1;
        if (rspeed < 1) rspeed = 1;
        delay(10);
      }
    }
  }
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
}