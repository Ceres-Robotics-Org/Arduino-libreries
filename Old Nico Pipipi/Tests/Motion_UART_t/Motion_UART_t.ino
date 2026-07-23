#include <Rover.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>

Rover rover;

void jsonArrayToFloatArray(JsonArray jsonArray, float floatArray[], size_t size) {
  for (size_t i = 0; i < size && i < jsonArray.size(); i++) {
    floatArray[i] = jsonArray[i];
  }
}

void readUART() {
  if (Serial.available() > 0) {
    String received_data = Serial.readStringUntil('\n');

    // Procesamiento del JSON recibido (se mantiene igual)
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, received_data);
    if (!error) {
      const char* destination = doc["destination"];
      const char* id = doc["id"];
      JsonArray data = doc["data"];

      if (strcmp(id, "bye") == 0) {
            wait_for_connection();
            rover.begin(); // Reinicializa la configuración
            return;
          }

      if (strcmp(destination, "M") == 0) {
        if (strcmp(id, "St") == 0) {
          float steppers[4];
          jsonArrayToFloatArray(data, steppers, 4);
          rover.set_pos_dir_steppers(steppers);
        }
        else if (strcmp(id, "Od") == 0) {
          float odrives[4];
          jsonArrayToFloatArray(data, odrives, 4);
          rover.set_vel_odrives(odrives);
          
        }
        else if (strcmp(id, "Lin") == 0) {
          float lineales[2];
          jsonArrayToFloatArray(data, lineales, 2);
          rover.set_pos_lin_motors(lineales);
        }
        else if (strcmp(id, "calSt") == 0) {
          float cal[3];
          jsonArrayToFloatArray(data, cal, 3);
          rover.update_cal_setts(cal);
        }
      }
    }
  }
}

void clearSerialBuffer() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void wait_for_connection() {
  unsigned long startTime = millis();
  bool connectionConfirmed = false;
  while (!connectionConfirmed) { // espera hasta 30 seg.
    StaticJsonDocument<128> doc;
    doc["id"] = "M";  // O "A" según corresponda
    doc["handshake"] = true;
    String out;
    serializeJson(doc, out);
    Serial.println(out);
    
    // Parpadea el LED mientras espera
    digitalWrite(13, HIGH);
    delay(200);
    digitalWrite(13, LOW);
    delay(200);
    
    if (Serial.available() > 0) {
      String ack = Serial.readStringUntil('\n');
      if (ack.indexOf("handshake_ack") >= 0) {
        connectionConfirmed = true;
      }
    }
  }
  // Una vez confirmado, el LED queda encendido
  clearSerialBuffer();
  digitalWrite(13, HIGH);
}

void setup() {
  Serial.begin(115200);
  pinMode(13, OUTPUT);
  wait_for_connection();
  rover.begin();
}

void loop() {
  readUART();
  rover.move_lin_motors();
  rover.update_steppers();
}
