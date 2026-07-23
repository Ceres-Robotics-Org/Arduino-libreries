// Main_Sensors.ino
#include <Arduino.h>
#include "SensorManager.h" // This now includes all sensor functionalities

void setup() {
  Serial.begin(115200);
  // while (!Serial); // Consider removing for headless operation
  delay(2000); // Increased delay to allow all sensors/serial to settle
  Serial.println("Teensy 4.1 – Lidars + GPS + AltIMU");
  
  //initSensors(); // Initializes Lidars
  initGPS();     // Initializes GPS on Wire1
  initAltIMU();  // Initializes AltIMU on Wire0
  
  Serial.println("\n--- Todas las inicializaciones completadas --- \n");
}

void loop() {
  static unsigned long lastSensor = 0, lastGPS = 0, lastAltIMU = 0;
  unsigned long now = millis();

  // Process Lidars (Modbus sensors)
  if (now - lastSensor >= 300) { // Adjust interval as needed
    lastSensor = now;
    // processSensors(); // Uncomment if Lidar processing logic is active
  }

  // Process GPS
  if (now - lastGPS >= 1000) { // Process GPS every 1 second
    lastGPS = now;
    processGPS();
  }

  // Process AltIMU for Heading
  if (now - lastAltIMU >= 200) { // Process AltIMU every 250 ms (4 Hz)
    lastAltIMU = now;
    processAltIMU(); 
  }
}