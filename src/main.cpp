#include <Arduino.h>
#include <Servo.h>
#include <math.h>

// --- HARDWARE PIN DEFINITIONS ---
const uint8_t SERVO1_PIN = 9;   // Base (Part 1)
const uint8_t SERVO2_PIN = 10;  // Arm / Shoulder (Part 2)
const uint8_t SERVO3_PIN = 11;  // Gripper (Part 3)

Servo servo1, servo2, servo3;

// =====================================================================
// === MODIFY SERVO ANGLE LIMITS HERE AFTER TESTING YOUR ARM (0-360) ===
// =====================================================================
// Right now all 3 servos can move the full 0 to 360 degrees.
// After testing your cardboard frame, change these numbers to restrict
// any servo so it does not hit the table or strain the motor!
const int S1_MIN_ANGLE = 0;    // Base minimum angle
const int S1_MAX_ANGLE = 360;  // Base maximum angle (e.g., change to 260 after test)

const int S2_MIN_ANGLE = 0;    // Arm minimum angle (lowest point before hitting table)
const int S2_MAX_ANGLE = 360;  // Arm maximum angle (highest lift)

const int S3_MIN_ANGLE = 0;    // Gripper minimum angle
const int S3_MAX_ANGLE = 360;  // Gripper maximum angle

// Safe overhead angle for Servo 2 (Arm) to lift over a 3D cube during automatic rerouting
const int SAFE_OVERHEAD_A2 = 42;
// =====================================================================

// --- PHYSICAL ARM DIMENSIONS (cm) ---
const float H_BASE = 8.0;   // Height from table to Servo 2 shaft (cm)
const float L_ARM  = 22.5;  // Length of Arm from Servo 2 to Gripper tip (cm)

// --- 3D RESTRICTED CUBE BOUNDS (Updated live from Dashboard) ---
float cubeXMin = -4.0, cubeXMax = 4.0;
float cubeYMin =  8.0, cubeYMax = 16.0;
float cubeZMin =  0.0, cubeZMax = 9.0;
bool cubeRestricted = true;

// Current & Waypoint Queue (Supports 3-Waypoint Overhead Rerouting)
int curA1 = 90, curA2 = 90, curA3 = 50;
int wpA1[3], wpA2[3], wpA3[3];
uint8_t totalWaypoints = 0;
uint8_t currentWpIndex = 0;
bool isMoving = false;

// Non-blocking Timer0 scheduling
unsigned long lastStepTime = 0;
const unsigned long STEP_INTERVAL_MS = 20;

// UART Buffer
const byte NUM_CHARS = 56;
char receivedChars[NUM_CHARS];
boolean newData = false;

// Maps 0-360 degrees to 500-2500us PWM pulse so Servo.h never clamps at 180
void writeServo360(Servo &s, int angle, int minLim, int maxLim) {
    angle = constrain(angle, minLim, maxLim);
    int pulseUs = map(angle, 0, 360, 500, 2500);
    s.writeMicroseconds(pulseUs);
}

// --- 3D FORWARD KINEMATICS: Converts (Base a1, Arm a2) -> 3D (X, Y, Z) in cm ---
void computeTip3D(int a1, int a2, float &x, float &y, float &z) {
    float yaw   = a1 * DEG_TO_RAD;          // 90 deg = straight forward (+Y)
    float pitch = (132.3 - a2) * DEG_TO_RAD; // Must match dashboard.py calibration

    float r = L_ARM * cos(pitch);
    z = H_BASE + L_ARM * sin(pitch);
    x = r * cos(yaw);
    y = r * sin(yaw);
}

// --- FULL ARM-LINK vs. 3D CUBE COLLISION CHECKER ---
// Checks the complete physical arm link from the shoulder pivot to the
// gripper tip, rather than checking only the gripper-tip point.
bool segmentIntersectsCube(float x0, float y0, float z0,
                           float x1, float y1, float z1) {
    float tMin = 0.0f;
    float tMax = 1.0f;

    const float p[3] = {x0, y0, z0};
    const float d[3] = {x1 - x0, y1 - y0, z1 - z0};
    const float bMin[3] = {cubeXMin, cubeYMin, cubeZMin};
    const float bMax[3] = {cubeXMax, cubeYMax, cubeZMax};

    for (int axis = 0; axis < 3; axis++) {
        if (fabs(d[axis]) < 0.00001f) {
            // The arm is parallel to this pair of cube faces.
            if (p[axis] < bMin[axis] || p[axis] > bMax[axis]) {
                return false;
            }
        } else {
            float t1 = (bMin[axis] - p[axis]) / d[axis];
            float t2 = (bMax[axis] - p[axis]) / d[axis];

            if (t1 > t2) {
                float temp = t1;
                t1 = t2;
                t2 = temp;
            }

            if (t1 > tMin) tMin = t1;
            if (t2 < tMax) tMax = t2;

            if (tMin > tMax) return false;
        }
    }

    // Includes touching the cube boundary as a collision.
    return true;
}

bool isInsideRestrictedCube(int a1, int a2) {
    if (!cubeRestricted) return false;

    float tipX, tipY, tipZ;
    computeTip3D(a1, a2, tipX, tipY, tipZ);

    // Shoulder pivot is directly above the base.
    return segmentIntersectsCube(
        0.0f, 0.0f, H_BASE,
        tipX, tipY, tipZ
    );
}

// Checks every intermediate step between (s1, s2) and (e1, e2)
bool isSegmentSafe3D(int s1, int s2, int e1, int e2) {
    int steps = max(abs(e1 - s1), abs(e2 - s2));
    if (steps == 0) return !isInsideRestrictedCube(e1, e2);
    for (int i = 1; i <= steps; i++) {
        int ia1 = s1 + ((long)(e1 - s1) * i) / steps;
        int ia2 = s2 + ((long)(e2 - s2) * i) / steps;
        if (isInsideRestrictedCube(ia1, ia2)) return false;
    }
    return true;
}

void sendTelemetry(const char* status, const char* msg) {
    float x, y, z;
    computeTip3D(curA1, curA2, x, y, z);
    Serial.print("<");
    Serial.print(status); Serial.print(",");
    Serial.print(curA1);  Serial.print(",");
    Serial.print(curA2);  Serial.print(",");
    Serial.print(curA3);  Serial.print(",");
    Serial.print(x, 1);   Serial.print(",");
    Serial.print(y, 1);   Serial.print(",");
    Serial.print(z, 1);   Serial.print(",");
    Serial.print(msg);
    Serial.println(">");
}

// dashboard.py recognises TARGET telemetry to draw the requested target marker.
// Keep the same eight-field packet structure used by sendTelemetry().
void sendTargetTelemetry(int a1, int a2, int a3) {
    float x, y, z;
    computeTip3D(a1, a2, x, y, z);
    Serial.print("<TARGET,");
    Serial.print(a1); Serial.print(",");
    Serial.print(a2); Serial.print(",");
    Serial.print(a3); Serial.print(",");
    Serial.print(x, 1); Serial.print(",");
    Serial.print(y, 1); Serial.print(",");
    Serial.print(z, 1); Serial.println(",REQUESTED_TARGET>");
}

// --- ON-CHIP COLLISION-AWARE MOTION PLANNER ---
void executeCommand(char cmd, int t1, int t2, int t3) {
    t1 = constrain(t1, S1_MIN_ANGLE, S1_MAX_ANGLE);
    t2 = constrain(t2, S2_MIN_ANGLE, S2_MAX_ANGLE);
    t3 = constrain(t3, S3_MIN_ANGLE, S3_MAX_ANGLE);

    // 1. Reject if target destination itself sits inside the restricted 3D cube
    if (isInsideRestrictedCube(t1, t2)) {
        PORTB |= (1 << PB5); // Turn ON Pin 13 Alert LED
        sendTelemetry("REJECT", "TARGET_INSIDE_RESTRICTED_CUBE");
        return;
    }

    // 2. Manual Jog / Nudge ('J')
    if (cmd == 'J') {
        if ((t1 != curA1 || t2 != curA2) && !isSegmentSafe3D(curA1, curA2, t1, t2)) {
            PORTB |= (1 << PB5);
            sendTelemetry("BLOCKED", "HITS_RESTRICTED_3D_CUBE");
            return;
        }
        PORTB &= ~(1 << PB5);
        isMoving = false;
        curA1 = t1; curA2 = t2; curA3 = t3;
        writeServo360(servo1, curA1, S1_MIN_ANGLE, S1_MAX_ANGLE);
        writeServo360(servo2, curA2, S2_MIN_ANGLE, S2_MAX_ANGLE);
        writeServo360(servo3, curA3, S3_MIN_ANGLE, S3_MAX_ANGLE);
        sendTelemetry("OK", "JOG_UPDATED");
        return;
    }

    // 3. Planned Move ('M') -> Check Direct Path First
    if (isSegmentSafe3D(curA1, curA2, t1, t2)) {
        PORTB &= ~(1 << PB5);
        sendTargetTelemetry(t1, t2, t3);
        wpA1[0] = t1; wpA2[0] = t2; wpA3[0] = t3;
        totalWaypoints = 1;
        currentWpIndex = 0;
        isMoving = true;
        sendTelemetry("APPROVED", "DIRECT_3D_PATH");
        return;
    }

    // 4. Direct Path Hits Cube -> Try 3-Waypoint Overhead Reroute (Lift -> Rotate -> Lower)
    int safeLift = constrain(SAFE_OVERHEAD_A2, S2_MIN_ANGLE, S2_MAX_ANGLE);
    if (isSegmentSafe3D(curA1, curA2, curA1, safeLift) &&
        isSegmentSafe3D(curA1, safeLift, t1, safeLift) &&
        isSegmentSafe3D(t1, safeLift, t1, t2)) {

        PORTB &= ~(1 << PB5);
        sendTargetTelemetry(t1, t2, t3);
        wpA1[0] = curA1; wpA2[0] = safeLift; wpA3[0] = curA3; // 1. Lift over cube
        wpA1[1] = t1;    wpA2[1] = safeLift; wpA3[1] = t3;    // 2. Rotate across cube
        wpA1[2] = t1;    wpA2[2] = t2;       wpA3[2] = t3;    // 3. Lower to target
        totalWaypoints = 3;
        currentWpIndex = 0;
        isMoving = true;
        sendTelemetry("REROUTED", "LIFTING_OVER_3D_CUBE");
    } else {
        PORTB |= (1 << PB5);
        sendTelemetry("REJECT", "NO_SAFE_PATH_AROUND_CUBE");
    }
}

void parseData() {
    char *tok = strtok(receivedChars, ",");
    if (!tok) return;
    char cmd = tok[0];

    // Update 3D Cube Bounds: <C,en,xmin,xmax,ymin,ymax,zmin,zmax>
    if (cmd == 'C') {
        tok = strtok(NULL, ","); if (!tok) return;
        cubeRestricted = (atoi(tok) == 1);
        tok = strtok(NULL, ","); if (!tok) return; cubeXMin = atof(tok);
        tok = strtok(NULL, ","); if (!tok) return; cubeXMax = atof(tok);
        tok = strtok(NULL, ","); if (!tok) return; cubeYMin = atof(tok);
        tok = strtok(NULL, ","); if (!tok) return; cubeYMax = atof(tok);
        tok = strtok(NULL, ","); if (!tok) return; cubeZMin = atof(tok);
        tok = strtok(NULL, ","); if (!tok) return; cubeZMax = atof(tok);
        sendTelemetry("CONFIG", cubeRestricted ? "3D_CUBE_ACTIVE" : "3D_CUBE_DISABLED");
        return;
    }

    tok = strtok(NULL, ","); if (!tok) return; int a1 = atoi(tok);
    tok = strtok(NULL, ","); if (!tok) return; int a2 = atoi(tok);
    tok = strtok(NULL, ","); if (!tok) return; int a3 = atoi(tok);

    if (cmd == 'J' || cmd == 'M') {
        executeCommand(cmd, a1, a2, a3);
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

        int target1 = wpA1[currentWpIndex];
        int target2 = wpA2[currentWpIndex];
        int target3 = wpA3[currentWpIndex];

        // Calculate the next joint state first. Never command the servos
        // into a configuration where any part of the arm intersects the cube.
        int nextA1 = curA1;
        int nextA2 = curA2;
        int nextA3 = curA3;

        if (nextA1 < target1) nextA1++; else if (nextA1 > target1) nextA1--;
        if (nextA2 < target2) nextA2++; else if (nextA2 > target2) nextA2--;
        if (nextA3 < target3) nextA3++; else if (nextA3 > target3) nextA3--;

        if (isInsideRestrictedCube(nextA1, nextA2)) {
            isMoving = false;
            totalWaypoints = 0;
            PORTB |= (1 << PB5);
            sendTelemetry("BLOCKED", "ARM_LINK_WOULD_HIT_RESTRICTED_CUBE");
            return;
        }

        curA1 = nextA1;
        curA2 = nextA2;
        curA3 = nextA3;

        writeServo360(servo1, curA1, S1_MIN_ANGLE, S1_MAX_ANGLE);
        writeServo360(servo2, curA2, S2_MIN_ANGLE, S2_MAX_ANGLE);
        writeServo360(servo3, curA3, S3_MIN_ANGLE, S3_MAX_ANGLE);

        if (curA1 == target1 && curA2 == target2 && curA3 == target3) {
            currentWpIndex++;
            if (currentWpIndex >= totalWaypoints) {
                isMoving = false;
                sendTelemetry("DONE", "TARGET_REACHED");
            }
        }
    }
}

void setup() {
    Serial.begin(9600);
    DDRB |= (1 << DDB5); // Pin 13 LED output
    PORTB &= ~(1 << PB5);

    servo1.attach(SERVO1_PIN, 500, 2500);
    servo2.attach(SERVO2_PIN, 500, 2500);
    servo3.attach(SERVO3_PIN, 500, 2500);

    writeServo360(servo1, curA1, S1_MIN_ANGLE, S1_MAX_ANGLE);
    writeServo360(servo2, curA2, S2_MIN_ANGLE, S2_MAX_ANGLE);
    writeServo360(servo3, curA3, S3_MIN_ANGLE, S3_MAX_ANGLE);

    sendTelemetry("BOOT", "360_3D_CUBE_GUARD_READY");
}

void loop() {
    recvWithStartEndMarkers();
    if (newData) {
        parseData();
        newData = false;
    }
    updateSmoothMotion();
}