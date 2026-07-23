#include <Motors.h>
#include <Arduino.h>
#include <ArduinoJson.h>
#include "OdrivesManager.h"
#include <FastLED.h>

#include "SensorManager.h" 

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ************************* LEDs Setup **************************************

#define LED_PIN     2
#define NUM_LEDS    90  // Cambia esto al número de LEDs de tu tira
#define BRIGHTNESS  100
#define LED_TYPE    WS2812
//#define COLOR_ORDER RBG
#define COLOR_ORDER RGB

CRGB leds[NUM_LEDS];

// **************************************************************************


Motors motors;

void jsonArrayToFloatArray(JsonArray jsonArray, float floatArray[], size_t size) {
  for (size_t i = 0; i < size && i < jsonArray.size(); i++) {
    floatArray[i] = jsonArray[i];
  }
}


void readUART() {
  if (Serial.available() > 0) {
    String received_data = Serial.readStringUntil('\n');

    // Procesamiento del JSON recibido (se mantiene igual)
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, received_data);
    if (!error) {
      const char* destination = doc["destination"];
      const char* id = doc["id"];
      JsonArray data = doc["data"];

      if (strcmp(id, "bye") == 0) {
            wait_for_connection();
            motors.begin(); // Reinicializa la configuración
            return;
          }

      if (strcmp(destination, "M") == 0) {
        if (strcmp(id, "St") == 0) {
          float steppers[4];
          jsonArrayToFloatArray(data, steppers, 4);
          motors.set_pos_dir_steppers(steppers);
          
        }
        else if (strcmp(id, "Od") == 0) {
          float odrives[4];
          jsonArrayToFloatArray(data, odrives, 4);
          moveMDrives(odrives);
          
        }
        else if (strcmp(id, "Lin") == 0) {
          float lineales[2];
          jsonArrayToFloatArray(data, lineales, 2);
          motors.set_pos_lin_motors(lineales);
        }
        else if (strcmp(id, "calSt") == 0) {
          float cal[3];
          jsonArrayToFloatArray(data, cal, 3);
          motors.update_cal_setts(cal);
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
  
  bool connectionConfirmed = false;
  while (!connectionConfirmed) { // espera hasta 30 seg.
    JsonDocument doc;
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


void send_feedback(){
  // Stream& output;

  JsonDocument doc;

  JsonObject Motion = doc["Motion"].to<JsonObject>();

  JsonArray Motion_Odrives = Motion["Odrives"].to<JsonArray>();
  
  JsonObject Motion_Odrives_0 = Motion_Odrives.add<JsonObject>();
  Motion_Odrives_0["nombre"] = "motor1";
  Motion_Odrives_0["corriente"] = motorsInfo[0].curr;
  Motion_Odrives_0["voltaje"] = motorsInfo[0].vol;
  Motion_Odrives_0["velocidad"] = motorsInfo[0].vel;
  Motion_Odrives_0["error"] = 0;

  JsonObject Motion_Odrives_1 = Motion_Odrives.add<JsonObject>();
  Motion_Odrives_1["nombre"] = "motor2";
  Motion_Odrives_1["corriente"] = motorsInfo[1].curr;
  Motion_Odrives_1["voltaje"] = motorsInfo[1].vol;
  Motion_Odrives_1["velocidad"] = motorsInfo[1].vel;
  Motion_Odrives_1["error"] = 0;

  JsonObject Motion_Odrives_2 = Motion_Odrives.add<JsonObject>();
  Motion_Odrives_2["nombre"] = "motor3";
  Motion_Odrives_2["corriente"] = motorsInfo[2].curr;
  Motion_Odrives_2["voltaje"] = motorsInfo[2].vol;
  Motion_Odrives_2["velocidad"] = motorsInfo[2].vel;
  Motion_Odrives_2["error"] = 0;

  JsonObject Motion_Odrives_3 = Motion_Odrives.add<JsonObject>();
  Motion_Odrives_3["nombre"] = "motor4";
  Motion_Odrives_3["corriente"] = motorsInfo[3].curr;
  Motion_Odrives_3["voltaje"] = motorsInfo[3].vol;
  Motion_Odrives_3["velocidad"] = motorsInfo[3].vel;
  Motion_Odrives_3["error"] = 0;

  JsonArray Motion_Steppers = Motion["Steppers"].to<JsonArray>();
  float* steppersPos = motors.getSteppersPos();
  Motion_Steppers.add(roundToDecimals(steppersPos[0], 1));
  Motion_Steppers.add(roundToDecimals(steppersPos[1], 1));
  Motion_Steppers.add(roundToDecimals(steppersPos[2], 1));
  Motion_Steppers.add(roundToDecimals(steppersPos[3], 1));

  JsonArray Motion_Lineales = Motion["Lineales"].to<JsonArray>();
  Motion_Lineales.add("pos1");
  Motion_Lineales.add("pos2");

  // Agregar a solo mandar cuando halla un update

  
  JsonObject Motion_GNSS = Motion["GNSS"].to<JsonObject>();
  
  // Buffer para convertir float a string para GPS
  char gps_buffer[16]; // Suficiente para formato como "-XXX.XXXXXXX" + null terminator

  // Formatear y asignar latitud
  dtostrf(Sensors.lat, 1, 7, gps_buffer); // (valor, ancho_minimo, precision_decimales, buffer)
  Motion_GNSS["lat"] = gps_buffer; 
  
  // Formatear y asignar longitud
  dtostrf(Sensors.lon, 1, 7, gps_buffer);
  Motion_GNSS["lon"] = gps_buffer;

  // Formatear y asignar altitud
  dtostrf(Sensors.alt, 1, 3, gps_buffer); // 3 decimales para altitud
  Motion_GNSS["alt"] = gps_buffer;


  Motion["heading"] = Sensors.heading;
  


  doc.shrinkToFit();  // optional

  //serializeJsonPretty(doc, Serial);

  serializeJson(doc, Serial); // Envia los datos del JSON
  Serial.println("\n");
}

void readSensors(){
  static unsigned long lastSensor = 0, lastGPS = 0, lastAltIMU = 0;
  unsigned long now = millis();

  // Process Lidars (Modbus sensors)
  if (now - lastSensor >= 300) { // Adjust interval as needed
    lastSensor = now;
    // processSensors(); 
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

void setup() {
  Serial.begin(115200);
  
  wait_for_connection();
  Serial.println("Motors :0"); 
  motors.begin();
  Serial.println("Motors Begin"); 
  if (!initOdriveCAN()) {
    Serial.println("CAN init failed");
    while (1) ;
  }

  waitForHeartbeats();
  enableClosedLoop();
  Serial.println("Nico: Pipipi");

  // Leds
  FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);

  // Sensors

  initGPS();     // Initializes GPS on Wire1
  initAltIMU();
  
  
}
unsigned long AdriveTime = millis();
unsigned long fedTime = millis();
bool siu = true;

void loop() {
  pumpCan();                        // service CAN callbacks

  readUART();
  motors.move_lin_motors();
  motors.update_steppers();
  getOdriveData();

  // Sensors

  readSensors();

  unsigned long CurrAdriveTime = millis();

  if ((CurrAdriveTime - fedTime) > 50){
      
      fedTime = millis();
      send_feedback();
    }

  
  if ((CurrAdriveTime - AdriveTime) > 1000){
    AdriveTime = millis();
    for(int i = 0; i < NUM_LEDS; i++){
      if(i < 22) {
        leds[i] = CRGB::Black;
      }
      else if(i < 62) {
        leds[i] = 0xFF001F;
      }
      else {
        leds[i] = CRGB::Black;
      }
    }
    FastLED.show();
  }
  

}
