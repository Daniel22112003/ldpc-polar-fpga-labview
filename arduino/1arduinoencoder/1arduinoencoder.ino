void setup() {
    Serial.begin(9600);
}

void loop() {
    if (Serial.available() >= 3) {

        byte mode_byte = Serial.read();
        byte high_byte = Serial.read();
        byte low_byte  = Serial.read();

        // Flush garbage if mode is not 0 or 1
        if (mode_byte != 0 && mode_byte != 1) {
            while (Serial.available()) Serial.read();
            return;
        }

        // Send exactly 3 raw bytes to LabVIEW
        // Serial.write sends BINARY bytes
        // Serial.print sends TEXT characters — do NOT use
        Serial.write(mode_byte);   // 0x00 = LDPC, 0x01 = Polar
        Serial.write(high_byte);   // encoded bits [15:8]
        Serial.write(low_byte);    // encoded bits [7:0]
    }
}