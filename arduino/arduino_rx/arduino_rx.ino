#include <SoftwareSerial.h>

SoftwareSerial fpgaSerial(10, 11);

int byteCount = 0;

void setup() {
    Serial.begin(9600);
    fpgaSerial.begin(9600);
    pinMode(13, OUTPUT);
    digitalWrite(13, LOW);
    delay(2000);
}

void loop() {
    if (Serial.available() > 0) {
        byte b = Serial.read();
        fpgaSerial.write(b);
        delay(5);
        
        byteCount++;
        if (byteCount == 17) {
            byteCount = 0;
            delay(50);
        }
        
        digitalWrite(13, HIGH);
        delay(1);
        digitalWrite(13, LOW);
    }
}