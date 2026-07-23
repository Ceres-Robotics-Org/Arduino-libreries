
#include <Arm.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <Servo.h>


Arm arm;
Servo servo270;


void jsonArrayToFloatArray(JsonArray jsonArray, float floatArray[], size_t size) {
  for (size_t i = 0; i < size && i < jsonArray.size(); i++) {
    floatArray[i] = jsonArray[i];
  }
}

void readUART() {
  if (Serial.available() > 0) {
    String received_data = Serial.readStringUntil('\n');

    if (received_data.length() == 0) return;
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, received_data);
    if (error) {
      Serial.println("Error parseando JSON");
      return;
    }
    const char* destination = doc["destination"];
    const char* id = doc["id"];
    JsonArray data = doc["data"];

    if (strcmp(id, "bye") == 0) {
          wait_for_connection();
          arm.begin(); // Reinicializa la configuración
          return;
        }

    if (strcmp(destination, "A") == 0) {
      if (strcmp(id, "St") == 0) {
        float steppers[4];
        jsonArrayToFloatArray(data, steppers, 4);
        arm.set_pos_dir_steppers(steppers);
      }
      else if (strcmp(id, "Od") == 0) {
        float odrives[2];
        jsonArrayToFloatArray(data, odrives, 2);
        //arm.set_pos_odrives(odrives);
      }
      else if (strcmp(id, "PicuPicu") == 0) {
        float picuPicu[2];
        jsonArrayToFloatArray(data, picuPicu, 2);
        servo270.write(picuPicu[0]);
        if (picuPicu[1] == 0) {
          digitalWrite(10, HIGH);
        }
        else {
          digitalWrite(10, LOW);
        }
      }
      else if (strcmp(id, "CM") == 0) {
        float info[3];
        jsonArrayToFloatArray(data, info, 3);
        if (info[2] == 0) {
          float cal_data[3] = {0, 0, 0};
          arm.update_cal_setts(cal_data);
        }
        else {
          float motor_id = 0;
          if (info[0] == 1.0) {
            motor_id = 0;
            float cal_data[3] = {info[1], motor_id, info[2]};
            arm.update_cal_setts(cal_data);
          }
          else if (info[0] == 2) {
            //  || info[0] == 3
            int id = info[0] - 2;
            arm.calibrate_odrive(id, info[1]);
          }
          else if (info[0] == 3){
            // Por ahora ;(. Este puede ir arriba con || info[0] == 3
          }
          else if (info[0] == 7 || info[0] == 8) {
            return;
          }
          else {
            motor_id = info[0] - 3;
            float cal_data[3] = {info[1], motor_id, info[2]};
            arm.update_cal_setts(cal_data);
          }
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
    doc["id"] = "A"; 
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
  servo270.write(40);
  digitalWrite(10, HIGH);
  digitalWrite(13, HIGH);
  
}

void setup() {
 
  Serial.begin(115200);
  pinMode(10, OUTPUT);
  pinMode(11, OUTPUT);
  pinMode(13, OUTPUT);

  digitalWrite(10, HIGH);

  wait_for_connection();
  servo270.attach(11);
  arm.begin();
}

void loop() {
  readUART();
  arm.update_steppers();
}
