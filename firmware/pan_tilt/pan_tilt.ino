
#include <Servo.h>

Servo pan;
Servo tilt;

char buffer[32];
byte index = 0;
bool overflow = false;

void setup() {
  Serial.begin(115200);

  pan.attach(9);
  tilt.attach(10);

  pan.write(90);
  tilt.write(90);
}

void loop() {
  int panAngle, tiltAngle;
  int newPan, newTilt;
  bool received = false;

  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n') {
      buffer[index] = '\0';

      if (!overflow &&
          sscanf(buffer, "%d,%d", &newPan, &newTilt) == 2) {
        panAngle = constrain(newPan, 20, 160);
        tiltAngle = constrain(newTilt, 40, 140);
        received = true;
      }

      index = 0;
      overflow = false;
    }
    else if (c != '\r') {
      if (index < sizeof(buffer) - 1) {
        buffer[index++] = c;
      } else {
        overflow = true;
      }
    }
  }

  if (received) {
    pan.write(panAngle);
    tilt.write(tiltAngle);
  }
}
