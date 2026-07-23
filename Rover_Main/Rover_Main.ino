#include <Motors.h>
#include <Arduino.h>
#include <ArduinoJson.h>
#include "OdrivesManager.h"
#include <FastLED.h>

#include <Bounce2.h>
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

// ************************* Servos Setup ***********************************

Adafruit_PWMServoDriver servos = Adafruit_PWMServoDriver(0x40);
#define PICU_PIN     5

// **************************************************************************

// ************************* Science Setup ***********************************

constexpr uint8_t PIN_LEFT  = 6;   // Switch izquierdo
constexpr uint8_t PIN_RIGHT = 7;   // Switch derecho
constexpr uint16_t DEBOUNCE_MS = 10;   // Tiempo de rebote típico

Bounce debLeft  = Bounce();
Bounce debRight = Bounce();

#define address 0x3F
#define  ON 1
#define OFF 0

unsigned int FAST;
unsigned char  mode_byte; 

bool UV = false;
bool hab = false; 

unsigned long UV_time = millis();
unsigned long hab_time = millis();

int UV_ON = 5000;
int hab_ON = 5000;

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

      else if (strcmp(destination, "A") == 0){
        if (strcmp(id, "St") == 0) {
          float steppers[4];
          jsonArrayToFloatArray(data, steppers, 4);
          motors.set_pos_Arm_stps(steppers);
          
        }
        else if (strcmp(id, "Od") == 0) {
          float odrives[2];
          jsonArrayToFloatArray(data, odrives, 2);
          moveADrives(odrives);
          
        }

        else if (strcmp(id, "PicuPicu") == 0) {
          float picuPicu[2];
          jsonArrayToFloatArray(data, picuPicu, 2);
          
          uint16_t pulse = map(picuPicu[0], 0, 180, 172, 565);
          
          servos.setPWM(0,0,pulse);
          if (picuPicu[1] == 0) {
            digitalWrite(PICU_PIN, HIGH);
          }
          else {
            digitalWrite(PICU_PIN, LOW);
          }
        }
      }

      else if (strcmp(destination, "Sc") == 0){
        if (strcmp(id, "Sc") == 0) {
          float science[4];
          jsonArrayToFloatArray(data, science, 4);

          Serial.println("-----------");
          Serial.println(science[0]);
          Serial.println("-----------");

          motors.set_pos_Science_stps(science[0]);
          uint16_t pulse = map(science[1], 0, 180, 172, 565);
          servos.setPWM(1,0,pulse);

          if (!UV && science[2] == 1){
            ch_mode(address,1, 1);
            UV = true;
            UV_time = millis();
          }

          if (!hab && science[3] == 1){
            ch_mode(address,2, 1);
            hab = true;
            hab_time = millis();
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

  JsonObject Arm = doc["Arm"].to<JsonObject>();

  JsonArray Arm_Odrives = Arm["Odrives"].to<JsonArray>();

  JsonObject Arm_Odrives_0 = Arm_Odrives.add<JsonObject>();
  Arm_Odrives_0["nombre"] = "motor1";
  Arm_Odrives_0["corriente"] = motorsInfo[4].curr;
  Arm_Odrives_0["voltaje"] = motorsInfo[4].vol;
  Arm_Odrives_0["posicion"] = motorsInfo[4].pos;
  Arm_Odrives_0["error"] = 0;

  JsonObject Arm_Odrives_1 = Arm_Odrives.add<JsonObject>();
  Arm_Odrives_1["nombre"] = "motor2";
  Arm_Odrives_1["corriente"] = motorsInfo[5].curr;
  Arm_Odrives_1["voltaje"] = motorsInfo[5].vol;
  Arm_Odrives_1["posicion"] = motorsInfo[5].pos;
  Arm_Odrives_1["error"] = 0;

  JsonArray Arm_Steppers = Arm["Steppers"].to<JsonArray>();
  Arm_Steppers.add(roundToDecimals(steppersPos[4], 1));
  Arm_Steppers.add(roundToDecimals(steppersPos[5], 1));
  Arm_Steppers.add(roundToDecimals(steppersPos[6], 1));
  Arm_Steppers.add(roundToDecimals(steppersPos[7], 1));
  Arm["servo"] = 0;
  Arm["PicuPicu"] = 0;

  JsonObject Science = doc["Science"].to<JsonObject>();

  Science["Stepper"] = roundToDecimals(steppersPos[8], 1);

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

  Motion_GNSS["updated"] = Sensors.updated;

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


void ch_mode(unsigned char addr, unsigned char channel, unsigned char mode){   

 switch (channel) { case 1 : channel =  7; break;
                    case 2 : channel =  6; break;
                    case 3 : channel =  5; break;
                    case 4 : channel =  4; break; }

 mode_byte &= ~(1<<(channel));
 mode_byte |= mode<<channel;

 Wire.beginTransmission(addr);             
 Wire.write(~mode_byte);               
 Wire.endTransmission();  
                      
}

void setup() {
  Serial.begin(115200);
  pinMode(PICU_PIN, OUTPUT);
  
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

  // Servos
  servos.begin();  
  servos.setPWMFreq(60);

  // Science

  pinMode(PIN_LEFT,  INPUT_PULLUP);
  pinMode(PIN_RIGHT, INPUT_PULLUP);

  debLeft.attach(PIN_LEFT);
  debRight.attach(PIN_RIGHT);

  debLeft.interval(DEBOUNCE_MS);
  debRight.interval(DEBOUNCE_MS);

  Wire.begin(); 
  FAST=500;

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

  // Science
  debLeft.update();
  debRight.update();
  const int switches[2] = {debLeft.read(), debRight.read()};
  motors.update_Science_switches(switches);

  // Sensors

  readSensors();


  unsigned long CurrAdriveTime = millis();

  if ((CurrAdriveTime - fedTime) > 50){
      
      fedTime = millis();
      send_feedback();
    }

  if ((CurrAdriveTime - UV_time) > UV_ON){
    UV = false;
    ch_mode(address,1,0);
  }

  if ((CurrAdriveTime - hab_time) > hab_ON){
    hab = false;
    ch_mode(address,2,0);
  }

  if ((CurrAdriveTime - AdriveTime) > 300){
    AdriveTime = millis();
    
    if (siu){
      
      //moveADrives(5);
      /*
      motors.moveServo(0, 90);
      motors.moveServo(1, 90);
      motors.moveServo(2, 90);
      motors.moveServo(3, 90);
      
      
      float steppers[4] = {0,0,0,0};
      motors.set_pos_Arm_stps(steppers);
      motors.set_pos_Sience_stps(0);
      */
      siu = false;
      
    }
    else {
      
      //moveADrives(0);
      /*
      motors.moveServo(0, 0);
      motors.moveServo(1, 0);
      motors.moveServo(2, 0);
      motors.moveServo(3, 0);
      
      
      float steppers[4] = {90,90,90,90};
      motors.set_pos_Arm_stps(steppers);
      motors.set_pos_Sience_stps(90);
      */
      siu = true;
    }

    //fill_solid(leds, NUM_LEDS, 0xFF001F);
    //fill_solid(leds, 50, CRGB::Black);

    for(int i = 0; i < NUM_LEDS; i++){
      if(i < 62) {
        leds[i] = 0xFF001F;
      }
      else {
        leds[i] = CRGB::Black;
      }
    }
  
    FastLED.show();

  }
}
