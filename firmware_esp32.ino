// UNTESTED example for an ESP32/Arduino + 2 DC motors on an L298N-style driver.
// Protocol from the PC: one letter + '\n'  (F B L R S).  Stops by itself if the PC goes silent.
const int L_FWD = 25, L_BWD = 26, R_FWD = 27, R_BWD = 14;   // change to your pins
const unsigned long TIMEOUT_MS = 600;
unsigned long lastRx = 0;

void drive(int lf, int lb, int rf, int rb) {
  digitalWrite(L_FWD, lf); digitalWrite(L_BWD, lb);
  digitalWrite(R_FWD, rf); digitalWrite(R_BWD, rb);
}

void setup() {
  Serial.begin(115200);
  int pins[] = {L_FWD, L_BWD, R_FWD, R_BWD};
  for (int p : pins) pinMode(p, OUTPUT);
  drive(0, 0, 0, 0);
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'F') drive(1, 0, 1, 0);
    else if (c == 'B') drive(0, 1, 0, 1);
    else if (c == 'L') drive(0, 1, 1, 0);   // left wheel back, right wheel forward
    else if (c == 'R') drive(1, 0, 0, 1);
    else if (c == 'S') drive(0, 0, 0, 0);
    if (c != '\n') lastRx = millis();
  }
  if (millis() - lastRx > TIMEOUT_MS) drive(0, 0, 0, 0);   // watchdog
  // add: bumper / cliff sensor inputs here -> drive(0,0,0,0) in hardware-level code
}
