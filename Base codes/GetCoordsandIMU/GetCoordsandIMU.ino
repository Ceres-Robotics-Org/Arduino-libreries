#include <Wire.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>

SFE_UBLOX_GNSS myGNSS;
unsigned long previousMillis = 0;
const unsigned long interval = 200; // leer cada 200 ms

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Wire1.begin();  
  if (!myGNSS.begin(Wire1, 0x42)) {
    Serial.println(F("u‑blox GNSS no detectado en I2C1. Revisa cableado."));
    while (1);
  }

  // Sólo UBX en I2C y 2 soluciones por segundo
  myGNSS.setI2COutput(COM_TYPE_UBX);
  myGNSS.setNavigationFrequency(2);
  myGNSS.setAutoPVT(true);                     // auto NAV‑PVT :contentReference[oaicite:0]{index=0}
  myGNSS.enableMessage(UBX_CLASS_NAV,           // habilita NAV‑ATT automático
                       UBX_NAV_ATT,
                       COM_PORT_I2C,
                       2);                     // 2 Hz :contentReference[oaicite:1]{index=1}
}

void loop() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;

    // getPVT() y getNAVATT() ya no bloquean, sólo recogen lo que esté en buffer
    if (myGNSS.getPVT()) {
      Serial.print(F("Lat: "));   Serial.println(myGNSS.getLatitude() / 1e7, 7);
      Serial.print(F("Lon: "));   Serial.println(myGNSS.getLongitude() / 1e7, 7);
      // …otros impresos de PVT…
    }

    if (myGNSS.getNAVATT()) {
      Serial.print(F("Roll: "));  Serial.println(myGNSS.getATTroll(), 2);
      Serial.print(F("Pitch: ")); Serial.println(myGNSS.getATTpitch(), 2);
      Serial.print(F("Yaw: "));   Serial.println(myGNSS.getATTheading(), 2);
    }
  }

  // aquí tus otras tareas, sin usar delay()
}
