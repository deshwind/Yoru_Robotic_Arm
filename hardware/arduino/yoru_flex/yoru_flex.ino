/*
  yoru_flex: read the two finger-pad force sensors and send them to the PC.

  Hardware (see docs/hardware.md):
    - 2 x FSR 402 force-sensitive resistors (or flex sensors) on the finger pads
    - each in a voltage divider with a 10 kOhm resistor to GND
        5V ---[FSR]---+--- A0 (left)  / A1 (right)
                      |
                    [10k]
                      |
                     GND
    - Arduino Uno / Nano (any board with 2 analog inputs and USB serial)

  Output, 100 times a second over USB serial (115200 baud), one line each:
      F <left_newtons> <right_newtons>
  e.g. "F 2.31 2.18". The ROS node arm_control/flex_serial_bridge turns these
  lines into /gripper/flex, the same topic the simulator publishes, so the
  grip controller works unchanged.

  CALIBRATE: put known weights on each pad (e.g. 100 g = 0.98 N, 500 g = 4.9 N),
  note the raw readings printed with 'R' mode (send the character 'r'), and
  fill in the tables below. Readings between table points are interpolated.
*/

const int PIN_LEFT = A0;
const int PIN_RIGHT = A1;

// raw ADC reading (0..1023)  ->  newtons. Example values for an FSR 402 with 10k;
// replace them with your own calibration.
const int N_CAL = 6;
const int RAW[N_CAL] = {0, 120, 300, 520, 700, 850};
const float NEWTONS[N_CAL] = {0.0, 0.3, 1.0, 3.0, 7.0, 15.0};

bool rawMode = false;

float toNewtons(int raw) {
  if (raw <= RAW[0]) return 0.0;
  for (int i = 1; i < N_CAL; i++) {
    if (raw <= RAW[i]) {
      float t = float(raw - RAW[i - 1]) / float(RAW[i] - RAW[i - 1]);
      return NEWTONS[i - 1] + t * (NEWTONS[i] - NEWTONS[i - 1]);
    }
  }
  return NEWTONS[N_CAL - 1];
}

int readSmooth(int pin) {  // average 4 readings to calm the noise
  long sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(pin);
  return sum / 4;
}

void setup() {
  Serial.begin(115200);
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') rawMode = true;   // print raw ADC values (for calibrating)
    if (c == 'f') rawMode = false;  // back to newtons
  }
  int l = readSmooth(PIN_LEFT), r = readSmooth(PIN_RIGHT);
  if (rawMode) {
    Serial.print("R "); Serial.print(l); Serial.print(' '); Serial.println(r);
  } else {
    Serial.print("F "); Serial.print(toNewtons(l), 2); Serial.print(' '); Serial.println(toNewtons(r), 2);
  }
  delay(10);  // ~100 Hz
}
