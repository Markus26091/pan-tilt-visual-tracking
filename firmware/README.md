# Arduino firmware

`pan_tilt/pan_tilt.ino` is the original user-supplied sketch, retained byte-for-byte. Open it in Arduino IDE, choose Arduino UNO and the actual serial port, then upload. The sketch uses the Arduino Servo library and 115200 baud serial. PAN is on D9; TILT is on D10. Both start at 90 degrees. Newline-terminated `pan,tilt` integer commands are parsed from a bounded buffer; the last valid message in a receive batch is applied. The firmware constrains PAN to 20–160 degrees and TILT to 40–140 degrees.

Keep the external servo supply positive rail separate from the USB-powered Arduino; connect common ground. Close Serial Monitor before launching Python. Disconnect power if the mechanism binds. This package has not been recompiled in Arduino IDE; it preserves the sketch reported working by the user.
