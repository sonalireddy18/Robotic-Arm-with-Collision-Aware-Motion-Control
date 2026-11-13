

// #include <Arduino.h>
// #include <Servo.h>

// // --- HARDWARE PIN DEFINITIONS ---
// const uint8_t SERVO1_PIN = 9;   // OC1A / PB1 (Base - Part 1)
// const uint8_t SERVO2_PIN = 10;  // OC1B / PB2 (Shoulder - Part 2)
// const uint8_t SERVO3_PIN = 11;  // PB3 (Gripper - Part 3)
// const uint8_t ESTOP_PIN  = 2;   // PD2 (Hardware External Interrupt INT0)

// Servo servo1, servo2, servo3;

// // Mechanical & Safe Limits (Adjust after attaching cardboard if needed)
// const int MIN_ANGLE = 10, MAX_ANGLE = 170;
// const int S2_MIN = 35, S2_MAX = 145;

// // Predefined Obstacle Zone (Base 70-110 deg, Shoulder <= 85 deg)
// const int OBS_A1_MIN = 70, OBS_A1_MAX = 110;
// const int OBS_A2_MIN = 10, OBS_A2_MAX = 85;
// const int SAFE_LIFT_A2 = 115;

// // --- FINITE STATE MACHINE (FSM) ---
// enum SystemState {
//     STATE_IDLE,
//     STATE_MOVING,
//     STATE_COLLISION_REJECTED,
//     STATE_ESTOP
// };

// volatile bool estopTriggered = false; // Modified inside ISR
// SystemState currentState = STATE_IDLE;

// // Current & Waypoint Queue (Max 3 waypoints: Lift -> Rotate -> Lower)
// int curA1 = 90, curA2 = 90, curA3 = 90;
// int wpA1[3], wpA2[3], wpA3[3];
// uint8_t totalWaypoints = 0;
// uint8_t currentWpIndex = 0;

// // Non-blocking Timer0 scheduling
// unsigned long lastStepTime = 0;
// const unsigned long STEP_INTERVAL_MS = 25; // Smooth 40Hz interpolation rate

// // UART Buffer
// const byte NUM_CHARS = 32;
// char receivedChars[NUM_CHARS];
// boolean newData = false;

// // --- HARDWARE INTERRUPT SERVICE ROUTINE (INT0 - Pin 2) ---
// void emergencyStopISR() {
//     estopTriggered = true;
// }

// // --- TELEMETRY TRANSMITTER (Arduino Uno -> Laptop) ---
// void sendTelemetry(const char* eventCode, const char* detail) {
//     Serial.print("<");
//     Serial.print(eventCode);
//     Serial.print(",");
//     Serial.print(curA1);
//     Serial.print(",");
//     Serial.print(curA2);
//     Serial.print(",");
//     Serial.print(curA3);
//     Serial.print(",");
//     Serial.print(detail);
//     Serial.println(">");
// }

// // --- ON-CHIP COLLISION DETECTOR ---
// bool isPointInObstacle(int a1, int a2) {
//     return (a1 >= OBS_A1_MIN && a1 <= OBS_A1_MAX) &&
//            (a2 >= OBS_A2_MIN && a2 <= OBS_A2_MAX);
// }

// // Simulates intermediate integer steps between (s1,s2) and (e1,e2) on the MCU
// bool isSegmentSafe(int s1, int s2, int e1, int e2) {
//     int maxSteps = max(abs(e1 - s1), abs(e2 - s2));
//     if (maxSteps == 0) return !isPointInObstacle(e1, e2);

//     for (int i = 1; i <= maxSteps; i++) {
//         int interpA1 = s1 + ((long)(e1 - s1) * i) / maxSteps;
//         int interpA2 = s2 + ((long)(e2 - s2) * i) / maxSteps;
//         if (isPointInObstacle(interpA1, interpA2)) {
//             return false; // Collision detected!
//         }
//     }
//     return true;
// }

// // --- ON-CHIP MOTION PLANNER ---
// void planTrajectory(int t1, int t2, int t3, bool instantStep) {
//     if (estopTriggered) {
//         sendTelemetry("ERR", "ESTOP_ACTIVE_RESET_REQUIRED");
//         return;
//     }

//     // Clamp to hardware limits
//     t1 = constrain(t1, MIN_ANGLE, MAX_ANGLE);
//     t2 = constrain(t2, S2_MIN, S2_MAX);
//     t3 = constrain(t3, MIN_ANGLE, MAX_ANGLE);

//     // 1. Check if destination itself is inside obstacle
//     if (isPointInObstacle(t1, t2)) {
//         currentState = STATE_COLLISION_REJECTED;
//         PORTB |= (1 << PB5); // Direct Register Write: Turn ON Pin 13 Alert LED
//         sendTelemetry("REJECT", "TARGET_IN_OBSTACLE");
//         return;
//     }

//     // Manual jogging or Gripper-only action
//     if (instantStep) {
//         if (!isSegmentSafe(curA1, curA2, t1, t2)) {
//             PORTB |= (1 << PB5);
//             sendTelemetry("BLOCKED", "MANUAL_OBSTACLE_HIT");
//             return;
//         }
//         PORTB &= ~(1 << PB5); // Clear Alert LED
//         curA1 = t1; curA2 = t2; curA3 = t3;
//         servo1.write(curA1);
//         servo2.write(curA2);
//         servo3.write(curA3);
//         sendTelemetry("OK", "JOG_OR_GRIP");
//         return;
//     }

//     // 2. Check Direct Path
//     if (isSegmentSafe(curA1, curA2, t1, t2)) {
//         PORTB &= ~(1 << PB5);
//         wpA1[0] = t1; wpA2[0] = t2; wpA3[0] = t3;
//         totalWaypoints = 1;
//         currentWpIndex = 0;
//         currentState = STATE_MOVING;
//         sendTelemetry("APPROVED", "DIRECT_PATH");
//         return;
//     }

//     // 3. Direct Path Blocked -> Compute 3-Waypoint Safe Overhead Trajectory
//     int w1_a1 = curA1, w1_a2 = SAFE_LIFT_A2;
//     int w2_a1 = t1,    w2_a2 = SAFE_LIFT_A2;

//     if (isSegmentSafe(curA1, curA2, w1_a1, w1_a2) &&
//         isSegmentSafe(w1_a1, w1_a2, w2_a1, w2_a2) &&
//         isSegmentSafe(w2_a1, w2_a2, t1, t2)) {

//         PORTB &= ~(1 << PB5);
//         wpA1[0] = w1_a1; wpA2[0] = w1_a2; wpA3[0] = curA3; // Waypoint 1: Lift
//         wpA1[1] = w2_a1; wpA2[1] = w2_a2; wpA3[1] = t3;    // Waypoint 2: Rotate across
//         wpA1[2] = t1;    wpA2[2] = t2;    wpA3[2] = t3;    // Waypoint 3: Lower
//         totalWaypoints = 3;
//         currentWpIndex = 0;
//         currentState = STATE_MOVING;
//         sendTelemetry("REROUTED", "WAYPOINT_AVOIDANCE");
//     } else {
//         currentState = STATE_COLLISION_REJECTED;
//         PORTB |= (1 << PB5);
//         sendTelemetry("REJECT", "NO_SAFE_TRAJECTORY");
//     }
// }

// // --- SERIAL PACKET PARSER ---
// // Accepts: <P,a1,a2,a3> (Planned move), <J,a1,a2,a3> (Manual Jog), <R,0,0,0> (Reset E-Stop)
// void parseData() {
//     char *tok = strtok(receivedChars, ",");
//     if (!tok) return;
//     char cmd = tok[0];

//     tok = strtok(NULL, ",");
//     if (!tok) return;
//     int a1 = atoi(tok);

//     tok = strtok(NULL, ",");
//     if (!tok) return;
//     int a2 = atoi(tok);

//     tok = strtok(NULL, ",");
//     if (!tok) return;
//     int a3 = atoi(tok);

//     if (cmd == 'R') {
//         estopTriggered = false;
//         currentState = STATE_IDLE;
//         PORTB &= ~(1 << PB5);
//         sendTelemetry("RESET", "SYSTEM_READY");
//     } else if (cmd == 'P') {
//         planTrajectory(a1, a2, a3, false);
//     } else if (cmd == 'J') {
//         planTrajectory(a1, a2, a3, true);
//     }
// }

// void recvWithStartEndMarkers() {
//     static boolean recvInProgress = false;
//     static byte ndx = 0;
//     char rc;

//     while (Serial.available() > 0 && !newData) {
//         rc = Serial.read();
//         if (recvInProgress) {
//             if (rc != '>') {
//                 receivedChars[ndx++] = rc;
//                 if (ndx >= NUM_CHARS) ndx = NUM_CHARS - 1;
//             } else {
//                 receivedChars[ndx] = '\0';
//                 recvInProgress = false;
//                 ndx = 0;
//                 newData = true;
//             }
//         } else if (rc == '<') {
//             recvInProgress = true;
//         }
//     }
// }

// // --- NON-BLOCKING TRAJECTORY INTERPOLATOR ---
// void updateMotionFSM() {
//     if (estopTriggered) {
//         if (currentState != STATE_ESTOP) {
//             currentState = STATE_ESTOP;
//             PORTB |= (1 << PB5);
//             sendTelemetry("ESTOP", "HARDWARE_INTERRUPT_TRIGGERED");
//         }
//         return;
//     }

//     if (currentState != STATE_MOVING) return;

//     unsigned long now = millis();
//     if (now - lastStepTime >= STEP_INTERVAL_MS) {
//         lastStepTime = now;

//         int target1 = wpA1[currentWpIndex];
//         int target2 = wpA2[currentWpIndex];
//         int target3 = wpA3[currentWpIndex];

//         if (curA1 < target1) curA1++;
//         else if (curA1 > target1) curA1--;

//         if (curA2 < target2) curA2++;
//         else if (curA2 > target2) curA2--;

//         if (curA3 < target3) curA3++;
//         else if (curA3 > target3) curA3--;

//         servo1.write(curA1);
//         servo2.write(curA2);
//         servo3.write(curA3);

//         if (curA1 == target1 && curA2 == target2 && curA3 == target3) {
//             currentWpIndex++;
//             if (currentWpIndex >= totalWaypoints) {
//                 currentState = STATE_IDLE;
//                 sendTelemetry("DONE", "TARGET_REACHED");
//             }
//         }
//     }
// }

// void setup() {
//     Serial.begin(9600);

//     // Direct Data Direction Register setup: Set PB5 (Pin 13 LED) as OUTPUT
//     DDRB |= (1 << DDB5);
//     PORTB &= ~(1 << PB5);

//     // Configure Pin 2 (INT0) with internal pull-up & falling-edge interrupt
//     pinMode(ESTOP_PIN, INPUT_PULLUP);
//     attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), emergencyStopISR, FALLING);

//     // Attach Servos (Uses 16-bit Timer1)
//     servo1.attach(SERVO1_PIN);
//     servo2.attach(SERVO2_PIN);
//     servo3.attach(SERVO3_PIN);

//     servo1.write(curA1);
//     servo2.write(curA2);
//     servo3.write(curA3);

//     sendTelemetry("BOOT", "ARDUINO_UNO_READY");
// }

// void loop() {
//     recvWithStartEndMarkers();
//     if (newData) {
//         parseData();
//         newData = false;
//     }
//     updateMotionFSM();
// }

#include <Arduino.h>
#include <Servo.h>

// --- HARDWARE PIN DEFINITIONS ---
const uint8_t SERVO1_PIN = 9;   // Base (Part 1)
const uint8_t SERVO2_PIN = 10;  // Shoulder (Part 2)
const uint8_t SERVO3_PIN = 11;  // Gripper (Part 3)

Servo servo1, servo2, servo3;

// Standard SG90 safe physical bounds (prevents buzzing at 0° and 180°)
const int MIN_ANGLE = 10;
const int MAX_ANGLE = 170;

// Current & Target Angles
int curA1 = 90, curA2 = 90, curA3 = 90;
int targetA1 = 90, targetA2 = 90, targetA3 = 90;
bool isMoving = false;

// Non-blocking Timer0 scheduling for smooth movement
unsigned long lastStepTime = 0;
const unsigned long STEP_INTERVAL_MS = 20; // 1 degree every 20ms

// UART Buffer
const byte NUM_CHARS = 32;
char receivedChars[NUM_CHARS];
boolean newData = false;

void sendTelemetry(const char* status, const char* msg) {
    Serial.print("<");
    Serial.print(status);
    Serial.print(",");
    Serial.print(curA1);
    Serial.print(",");
    Serial.print(curA2);
    Serial.print(",");
    Serial.print(curA3);
    Serial.print(",");
    Serial.print(msg);
    Serial.println(">");
}

// Accepts:
// <J,a1,a2,a3> -> Immediate Jog / Nudge
// <M,a1,a2,a3> -> Smooth Interpolated Move to Target
void parseData() {
    char *tok = strtok(receivedChars, ",");
    if (!tok) return;
    char cmd = tok[0];

    tok = strtok(NULL, ",");
    if (!tok) return;
    int a1 = constrain(atoi(tok), MIN_ANGLE, MAX_ANGLE);

    tok = strtok(NULL, ",");
    if (!tok) return;
    int a2 = constrain(atoi(tok), MIN_ANGLE, MAX_ANGLE);

    tok = strtok(NULL, ",");
    if (!tok) return;
    int a3 = constrain(atoi(tok), MIN_ANGLE, MAX_ANGLE);

    if (cmd == 'J') {
        isMoving = false;
        curA1 = targetA1 = a1;
        curA2 = targetA2 = a2;
        curA3 = targetA3 = a3;

        servo1.write(curA1);
        servo2.write(curA2);
        servo3.write(curA3);
        sendTelemetry("OK", "JOG_UPDATED");
    } 
    else if (cmd == 'M') {
        targetA1 = a1;
        targetA2 = a2;
        targetA3 = a3;
        isMoving = true;
        sendTelemetry("MOVING", "EXECUTING_DIRECT_MOVE");
    }
}

void recvWithStartEndMarkers() {
    static boolean recvInProgress = false;
    static byte ndx = 0;
    char rc;

    while (Serial.available() > 0 && !newData) {
        rc = Serial.read();
        if (recvInProgress) {
            if (rc != '>') {
                receivedChars[ndx++] = rc;
                if (ndx >= NUM_CHARS) ndx = NUM_CHARS - 1;
            } else {
                receivedChars[ndx] = '\0';
                recvInProgress = false;
                ndx = 0;
                newData = true;
            }
        } else if (rc == '<') {
            recvInProgress = true;
        }
    }
}

void updateSmoothMotion() {
    if (!isMoving) return;

    unsigned long now = millis();
    if (now - lastStepTime >= STEP_INTERVAL_MS) {
        lastStepTime = now;

        if (curA1 < targetA1) curA1++;
        else if (curA1 > targetA1) curA1--;

        if (curA2 < targetA2) curA2++;
        else if (curA2 > targetA2) curA2--;

        if (curA3 < targetA3) curA3++;
        else if (curA3 > targetA3) curA3--;

        servo1.write(curA1);
        servo2.write(curA2);
        servo3.write(curA3);

        if (curA1 == targetA1 && curA2 == targetA2 && curA3 == targetA3) {
            isMoving = false;
            sendTelemetry("DONE", "TARGET_REACHED");
        }
    }
}

void setup() {
    Serial.begin(9600);

    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);
    servo3.attach(SERVO3_PIN);

    servo1.write(curA1);
    servo2.write(curA2);
    servo3.write(curA3);

    sendTelemetry("BOOT", "TEST_FIRMWARE_READY");
}

void loop() {
    recvWithStartEndMarkers();
    if (newData) {
        parseData();
        newData = false;
    }
    updateSmoothMotion();
}




// #include <Arduino.h>
// #include <Servo.h>

// Servo servo1;
// Servo servo2;
// Servo servo3;

// const int SERVO1_PIN = 9;
// const int SERVO2_PIN = 10;
// const int SERVO3_PIN = 11;

// int currentAngle1 = 90;
// int currentAngle2 = 90;
// int currentAngle3 = 90;

// // Non-blocking serial packet parser
// const byte NUM_CHARS = 32;
// char receivedChars[NUM_CHARS];
// boolean newData = false;

// void parseData() {
//     // Format expected: "angle1,angle2,angle3"
//     char *strtokIndex;

//     strtokIndex = strtok(receivedChars, ",");
//     if (strtokIndex == NULL) return;
//     int a1 = atoi(strtokIndex);

//     strtokIndex = strtok(NULL, ",");
//     if (strtokIndex == NULL) return;
//     int a2 = atoi(strtokIndex);

//     strtokIndex = strtok(NULL, ",");
//     if (strtokIndex == NULL) return;
//     int a3 = atoi(strtokIndex);

//     // Apply valid angles
//     if (a1 >= 10 && a1 <= 170) {
//         currentAngle1 = a1;
//         servo1.write(currentAngle1);
//     }
//     if (a2 >= 10 && a2 <= 170) {
//         currentAngle2 = a2;
//         servo2.write(currentAngle2);
//     }
//     if (a3 >= 10 && a3 <= 170) {
//         currentAngle3 = a3;
//         servo3.write(currentAngle3);
//     }
// }

// void recvWithStartEndMarkers() {
//     static boolean recvInProgress = false;
//     static byte ndx = 0;
//     char startMarker = '<';
//     char endMarker = '>';
//     char rc;

//     while (Serial.available() > 0 && newData == false) {
//         rc = Serial.read();

//         if (recvInProgress == true) {
//             if (rc != endMarker) {
//                 receivedChars[ndx] = rc;
//                 ndx++;
//                 if (ndx >= NUM_CHARS) {
//                     ndx = NUM_CHARS - 1; // Prevent buffer overrun
//                 }
//             } else {
//                 receivedChars[ndx] = '\0'; // Terminate string
//                 recvInProgress = false;
//                 ndx = 0;
//                 newData = true;
//             }
//         } else if (rc == startMarker) {
//             recvInProgress = true;
//         }
//     }
// }

// void setup() {
//     Serial.begin(9600);

//     servo1.attach(SERVO1_PIN);
//     servo2.attach(SERVO2_PIN);
//     servo3.attach(SERVO3_PIN);

//     servo1.write(currentAngle1);
//     servo2.write(currentAngle2);
//     servo3.write(currentAngle3);
// }

// void loop() {
//     recvWithStartEndMarkers();
//     if (newData) {
//         parseData();
//         newData = false;
//     }
// }
