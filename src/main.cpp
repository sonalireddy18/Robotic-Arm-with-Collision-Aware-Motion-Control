#include <Arduino.h>
#include <Servo.h>

Servo servo1;
Servo servo2;
Servo servo3;

const int SERVO1_PIN = 9;
const int SERVO2_PIN = 10;
const int SERVO3_PIN = 11;

int currentAngle1 = 90;
int currentAngle2 = 90;
int currentAngle3 = 90;

// Non-blocking serial packet parser
const byte NUM_CHARS = 32;
char receivedChars[NUM_CHARS];
boolean newData = false;

void parseData() {
    // Format expected: "angle1,angle2,angle3"
    char *strtokIndex;

    strtokIndex = strtok(receivedChars, ",");
    if (strtokIndex == NULL) return;
    int a1 = atoi(strtokIndex);

    strtokIndex = strtok(NULL, ",");
    if (strtokIndex == NULL) return;
    int a2 = atoi(strtokIndex);

    strtokIndex = strtok(NULL, ",");
    if (strtokIndex == NULL) return;
    int a3 = atoi(strtokIndex);

    // Apply valid angles
    if (a1 >= 10 && a1 <= 170) {
        currentAngle1 = a1;
        servo1.write(currentAngle1);
    }
    if (a2 >= 10 && a2 <= 170) {
        currentAngle2 = a2;
        servo2.write(currentAngle2);
    }
    if (a3 >= 10 && a3 <= 170) {
        currentAngle3 = a3;
        servo3.write(currentAngle3);
    }
}

void recvWithStartEndMarkers() {
    static boolean recvInProgress = false;
    static byte ndx = 0;
    char startMarker = '<';
    char endMarker = '>';
    char rc;

    while (Serial.available() > 0 && newData == false) {
        rc = Serial.read();

        if (recvInProgress == true) {
            if (rc != endMarker) {
                receivedChars[ndx] = rc;
                ndx++;
                if (ndx >= NUM_CHARS) {
                    ndx = NUM_CHARS - 1; // Prevent buffer overrun
                }
            } else {
                receivedChars[ndx] = '\0'; // Terminate string
                recvInProgress = false;
                ndx = 0;
                newData = true;
            }
        } else if (rc == startMarker) {
            recvInProgress = true;
        }
    }
}

void setup() {
    Serial.begin(9600);

    servo1.attach(SERVO1_PIN);
    servo2.attach(SERVO2_PIN);
    servo3.attach(SERVO3_PIN);

    servo1.write(currentAngle1);
    servo2.write(currentAngle2);
    servo3.write(currentAngle3);
}

void loop() {
    recvWithStartEndMarkers();
    if (newData) {
        parseData();
        newData = false;
    }
}