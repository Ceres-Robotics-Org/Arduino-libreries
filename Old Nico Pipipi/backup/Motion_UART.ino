#include <Rover.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>

Rover rover;
static unsigned long lastTime = 0;

void jsonArrayToFloatArray(JsonArray jsonArray, float floatArray[], size_t size) {
  for (size_t i = 0; i < size && i < jsonArray.size(); i++) {
    floatArray[i] = jsonArray[i];
  }
}


void readUART() {
  // Verificar si hay datos disponibles en el puerto UART

  if (Serial.available() > 0) {

    String received_data = Serial.readStringUntil('\n');
    //Serial.println("Datos recibidos: " + received_data);

    // Parsear el JSON recibido
    JsonDocument doc;  // Usar JsonDocument en lugar de StaticJsonDocument
    DeserializationError error = deserializeJson(doc, received_data);

    if (!error) {
      // Procesar el mensaje recibido
      const char* destination = doc["destination"];
      const char* id = doc["id"];
      JsonArray data = doc["data"];

      if (strcmp(destination, "M") == 0) {
        if (strcmp(id, "St") == 0) {
          float steppers[4];
          jsonArrayToFloatArray(data, steppers, 4);

          rover.set_pos_dir_steppers(steppers);

        } else if (strcmp(id, "Od") == 0) {
          float odrives[4];
          jsonArrayToFloatArray(data, odrives, 4);

          rover.set_vel_odrives(odrives);
        } else if (strcmp(id, "Lin") == 0) {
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

void sendFeedback() {

  JsonDocument response_doc;
  response_doc["Lidar1"] = random(0, 1000);
  response_doc["Lidar2"] = random(0, 1000);
  JsonArray imu = response_doc["IMU"].to<JsonArray>();  // Usar to<JsonArray>()
  imu.add(random(0, 1000));
  imu.add(random(0, 1000));
  imu.add(random(0, 1000));
  JsonArray odrives = response_doc["Odrives"].to<JsonArray>();  // Usar to<JsonArray>()
  odrives.add(random(0, 1000));
  odrives.add(random(0, 1000));
  odrives.add(random(0, 1000));
  odrives.add(random(0, 1000));
  JsonArray steppers = response_doc["Steppers"].to<JsonArray>();  // Usar to<JsonArray>()
  steppers.add(random(0, 1000));
  steppers.add(random(0, 1000));
  steppers.add(random(0, 1000));
  steppers.add(random(0, 1000));
  JsonArray gps = response_doc["GPS"].to<JsonArray>();  // Usar to<JsonArray>()
  gps.add(random(0, 1000));
  gps.add(random(0, 1000));
  gps.add(random(0, 1000));
  gps.add(random(0, 1000));

  // Enviar la respuesta en formato JSON
  String response;
  serializeJson(response_doc, response);
  Serial1.println(response);
}

void setup() {
  // Inicialización del puerto UART
  Serial.begin(9600);
  Serial1.begin(115200);

  rover.begin();
}

void loop() {
  readUART();

  rover.move_lin_motors();
  rover.update_steppers();
  //rover.update_odrives();
  unsigned long currentTime = millis();
  /*
  if (currentTime - lastTime >= 200) {
    sendFeedback();  
    lastTime = currentTime;
  }*/
}