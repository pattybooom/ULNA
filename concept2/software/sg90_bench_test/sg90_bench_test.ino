// ULNA — SG90 bench test (Arduino Uno). Practises the same joint moves as the real arm
// with 3 cheap micro servos on a breadboard. NOT for driving the arm itself:
// an SG90 gives ~1.8 kg·cm, the ULNA shoulder needs ~10 kg·cm, and it won't fit the pockets.
//
// Wiring: servo signal (orange) -> D9, D10, D11. Servo red -> breadboard +5 V rail fed by
// a separate 5 V >= 2 A supply. Servo brown -> GND rail. Join the supply GND to the Uno GND.
// Never power the servos from the Uno's 5 V pin.
#include <Servo.h>

Servo shoulder, elbow, wrist;               // stand-ins for J2, J3, J4
const int LIM[3] = {100, 85, 70};           // same +/- limits as the real arm (deg)

// waypoints in "arm degrees" (0 = straight up), from ulna_kinematics.py --demo
const int WP[][3] = {{0, 0, 0}, {25, 65, 65}, {38, 66, 66}, {25, 65, 65}, {0, 0, 0}};
const int N = sizeof(WP) / sizeof(WP[0]);

int toServo(int armDeg, int lim) {
  armDeg = constrain(armDeg, -lim, lim);
  return 90 + armDeg * 90 / 100;             // SG90 only turns 0..180, so scale the range down
}

void setup() {
  shoulder.attach(9); elbow.attach(10); wrist.attach(11);
  Serial.begin(115200);
}

void loop() {
  for (int i = 0; i + 1 < N; i++) {
    for (int s = 0; s <= 40; s++) {           // smooth interpolation, 40 steps per move
      float t = (1 - cos(PI * s / 40.0)) / 2;
      int a[3];
      for (int k = 0; k < 3; k++) a[k] = WP[i][k] + (WP[i + 1][k] - WP[i][k]) * t;
      shoulder.write(toServo(a[0], LIM[0]));
      elbow.write(toServo(a[1], LIM[1]));
      wrist.write(toServo(a[2], LIM[2]));
      delay(25);
    }
    Serial.print("reached waypoint "); Serial.println(i + 1);
    delay(500);
  }
}
