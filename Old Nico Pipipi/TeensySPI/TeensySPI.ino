#include <SPI.h>

const int CS_PIN = 10;  // Chip Select pin
const int BUFFER_SIZE = 512;  // Buffer size for receiving data (you can adjust this)

byte buffer[BUFFER_SIZE];  // Data buffer

void setup() {
  Serial.begin(9600);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);  // Ensure CS pin is inactive
  SPI.begin();
}

void loop() {
  // Wait for the master to pull CS low and send data
  if (digitalRead(CS_PIN) == LOW) {
    // Read multiple bytes from the SPI bus
    for (int i = 0; i < BUFFER_SIZE; i++) {
      buffer[i] = SPI.transfer(0x00);  // Send dummy byte and read incoming data
    }
    
    // Send back acknowledgment data (can be same size or smaller, depending on the test)
    for (int i = 0; i < BUFFER_SIZE; i++) {
      SPI.transfer(buffer[i]);  // Echo back the received data (or send other data)
    }

    // Print some of the received data to the Serial monitor for verification (optional)
    Serial.print("Received first bytes: ");
    for (int i = 0; i < 10; i++) {
      Serial.print(buffer[i], HEX);
      Serial.print(" ");
    }
    Serial.println();
  }
}
