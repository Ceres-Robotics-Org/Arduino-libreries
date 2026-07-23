/*  Teensy 4.1  –  Homing y conteo de pulsos entre dos finales de carrera
    Pines:
      - Switch izquierdo  → pin 6 (usa INPUT_PULLUP, activa a LOW)
      - Switch derecho    → pin 7 (usa INPUT_PULLUP, activa a LOW)
      - Stepper STEP      → pin 
      - Stepper DIR       → pin 

    Flujo:
      1. Mover en dirección “izquierda” hasta que se active el switch izquierdo.
      2. Detener, resetear contador.
      3. Cambiar dirección a “derecha” y contar los pulsos enviados
         hasta que se active el switch derecho.
      4. Imprimir por Serial el total de pulsos enviados.
      
      25 cm coso de ciencias
*/

#include <Bounce2.h>

// --- Pines y constantes ---
constexpr uint8_t PIN_LEFT      = 6;
constexpr uint8_t PIN_RIGHT     = 7;
constexpr uint8_t PIN_STEP      = 3;
constexpr uint8_t PIN_DIR       = 4;
constexpr uint16_t DEBOUNCE_MS  = 10;
constexpr uint16_t STEP_DELAY_US = 500;  // microsegundos entre cambio de STEP

// --- Objetos de debounce ---
Bounce debLeft  = Bounce();
Bounce debRight = Bounce();

// --- Auxiliares de lectura de switch ---
inline bool isLeftPressed()  { return debLeft.read()  == LOW; }
inline bool isRightPressed() { return debRight.read() == LOW; }

// --- Genera un pulso al driver stepper ---
void stepPulse() {
  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(STEP_DELAY_US);
  digitalWrite(PIN_STEP, LOW);
  delayMicroseconds(STEP_DELAY_US);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LEFT,  INPUT_PULLUP);
  pinMode(PIN_RIGHT, INPUT_PULLUP);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR,  OUTPUT);

  debLeft.attach(PIN_LEFT);
  debLeft.interval(DEBOUNCE_MS);
  debRight.attach(PIN_RIGHT);
  debRight.interval(DEBOUNCE_MS);

  // *** Inicializar estado de los switches ***
  debLeft.update();
  debRight.update();

  Serial.println("\n=== Sistema iniciado. Iniciando homing... ===");

  // Asegurarnos de que el switch izquierdo está liberado antes de empezar
  while (isLeftPressed()) {
    debLeft.update();
    delay(5);
  }
  Serial.println("\n=== :0000000000===");
  // 1) Homing hacia switch izquierdo
  digitalWrite(PIN_DIR, HIGH);  
  while (!isLeftPressed()) {
    debLeft.update();
    stepPulse();
  }
  Serial.println("Switch izquierdo alcanzado.");

  // 2) Reset de contador y cambio de dirección
  long pulseCount = 0;
  digitalWrite(PIN_DIR, LOW);

  // 3) Mover y contar pulsos hasta switch derecho
  while (!isRightPressed()) {
    debRight.update();
    stepPulse();
    pulseCount++;
  }
  Serial.printf("Switch derecho alcanzado.\nTotal de pulsos enviados: %ld\n", pulseCount);

  Serial.println("=== Proceso completado ===");
}


void loop(){

}