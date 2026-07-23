/* Teensy 4.1 – Control temporizado de dos relés (no-bloqueante)
 *
 *  ┌───────────┐
 *  │  RELÉ 1   │  IN → pin 3   (salida digital)
 *  │  RELÉ 2   │  IN → pin 4   (salida digital)
 *  └───────────┘
 *
 *  Cada relé se alimenta externamente y su entrada lógica
 *  se controla desde la Teensy (HIGH = ON en la mayoría de módulos).
 *
 *  ⚠️  En Teensy 4.1 los pines 3 y 4; 
 *     no uses Serial1 si pretendes controlar los relés con ellos.
 */

#include <Arduino.h>
#include <elapsedMillis.h>   // Librería incluida en Teensyduino

//--- Configuración de hardware ------------------------------------
constexpr uint8_t RELAY1_PIN = 3;
constexpr uint8_t RELAY2_PIN = 4;

//--- Tiempos de conmutación (ms) ----------------------------------
//    Ajusta a tu necesidad; ON y OFF pueden ser distintos.
constexpr uint32_t RELAY1_ON_MS  = 5000;   // 5 s encendido
constexpr uint32_t RELAY1_OFF_MS = 5000;   // 2 s apagado

constexpr uint32_t RELAY2_ON_MS  = 4000;   // 3 s encendido
constexpr uint32_t RELAY2_OFF_MS = 4000;   // 3 s apagado

//--- Variables de control -----------------------------------------
elapsedMillis timer1;     // Cronómetros independientes
elapsedMillis timer2;
bool relay1State = false; // false = OFF
bool relay2State = false;

void setup() {
  pinMode(RELAY1_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);

  digitalWrite(RELAY1_PIN, LOW);   // Arranca con ambos relés OFF
  digitalWrite(RELAY2_PIN, LOW);

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}   // Espera consola máx. 3 s
  Serial.println(">> Control de relés iniciado <<");
}

void loop() {
  // Actualiza cada relé con su propio temporizador
  handleRelay(RELAY1_PIN, relay1State, timer1, RELAY1_ON_MS, RELAY1_OFF_MS);
  handleRelay(RELAY2_PIN, relay2State, timer2, RELAY2_ON_MS, RELAY2_OFF_MS);

  // … aquí puedes ejecutar más código sin que los temporizadores estorben …
}

//------------------------------------------------------------------
//  Función genérica para manejar cualquier relé con lógica no-bloqueante
//------------------------------------------------------------------
void handleRelay(uint8_t pin,
                 bool &state,
                 elapsedMillis &t,
                 uint32_t onMs,
                 uint32_t offMs)
{
  uint32_t objetivo = state ? onMs : offMs;   // Tiempo límite según estado
  if (t >= objetivo) {
    state = !state;               // Conmuta estado
    digitalWrite(pin, state ? HIGH : LOW);
    t = 0;                        // Reinicia cronómetro

    Serial.printf("Pin %d -> %s\n", pin, state ? "ON" : "OFF");
  }
}
