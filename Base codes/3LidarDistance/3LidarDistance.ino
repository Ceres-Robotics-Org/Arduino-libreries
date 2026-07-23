#include <Arduino.h>
#include <ModbusMaster.h>

#define NUM_SENSORS 3

ModbusMaster masters[NUM_SENSORS];
HardwareSerial* sensorSerials[NUM_SENSORS] = { &Serial1, &Serial2, &Serial3 };
bool isConnected[NUM_SENSORS]    = { false, false, false };
uint16_t timeout_count[NUM_SENSORS] = { 0, 0, 0 };

void recfgSensor(int idx) {
  masters[idx].writeSingleRegister(0,   0);
  masters[idx].writeSingleRegister(61,  0x0001);
  masters[idx].writeSingleRegister(66,  200);
  masters[idx].writeSingleRegister(3,   0x0001);
}

bool checkConnect(int idx) {
  uint8_t result = masters[idx].readInputRegisters(22, 4);
  return (result == masters[idx].ku8MBSuccess);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Teensy 4.1 - 3 Sensores de Distancia");

  // Inicializar puertos seriales de los sensores
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorSerials[i]->begin(115200, SERIAL_8N1);
    masters[i].begin(1, *sensorSerials[i]);  // dirección Modbus = 1
  }
  delay(100);
}

void loop() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    // Intentar conectar si no está conectado
    if (!isConnected[i]) {
      if (checkConnect(i)) {
        isConnected[i] = true;
        timeout_count[i] = 0;
        recfgSensor(i);
        Serial.print("Sensor "); Serial.print(i+1);
        Serial.println(" conectado y reconfigurado.");
      }
    }
    // Si ya está conectado, leer tramas de 9 bytes
    else {
      HardwareSerial* ser = sensorSerials[i];
      if (ser->available()) {
        timeout_count[i] = 0;
        delay(1);
        uint8_t buf[9];
        int len = 0;
        while (ser->available() && len < 9) {
          buf[len++] = ser->read();
        }
        if (len >= 9) {
          uint16_t raw = (uint16_t)((buf[3] << 8) | buf[4]);
          Serial.print("Sensor "); Serial.print(i+1);
          Serial.print(" - Distancia cruda: ");
          Serial.println(raw);
        }
      } else {
        if (++timeout_count[i] > 20) {
          isConnected[i] = false;
          timeout_count[i] = 0;
          Serial.print("Sensor "); Serial.print(i+1);
          Serial.println(" desconectado, reintentando...");
        }
      }
    }
  }
  delay(10);
}
