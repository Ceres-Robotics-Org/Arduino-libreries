/*  Teensy 4.1  –  Lectura de dos finales de carrera con debounce
    Pines:
      - Switch izquierdo  → pin 6
      - Switch derecho   → pin 7
    Cableado:
      Cada switch conecta su pin a GND cuando se pulsa.
      Por eso usamos INPUT_PULLUP (reposo = HIGH, pulsado = LOW).
*/
  
#include <Bounce2.h>

// --- Constantes de hardware ---
constexpr uint8_t PIN_LEFT  = 6;   // Switch izquierdo
constexpr uint8_t PIN_RIGHT = 7;   // Switch derecho
constexpr uint16_t DEBOUNCE_MS = 10;   // Tiempo de rebote típico

// --- Objetos de la librería Bounce2 ---
Bounce debLeft  = Bounce();
Bounce debRight = Bounce();

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) { /* espera 4 s por consola */ }

  pinMode(PIN_LEFT,  INPUT_PULLUP);
  pinMode(PIN_RIGHT, INPUT_PULLUP);

  debLeft.attach(PIN_LEFT);
  debRight.attach(PIN_RIGHT);

  debLeft.interval(DEBOUNCE_MS);
  debRight.interval(DEBOUNCE_MS);

  Serial.println("Sistema iniciado.\n");
}

void loop() {
  // Actualizamos el estado con rebote
  bool changedL = debLeft.update();
  bool changedR = debRight.update();

  if (changedL || changedR) {
    // Mensaje compacto cada vez que alguno cambia
    Serial.printf("Izq: %s | Der: %s\n",
                  isLeftPressed()  ? "PRESIONADO" : "libre",
                  isRightPressed() ? "PRESIONADO" : "libre");
  }

  // … aquí podrías añadir lógica de control (parar motores, etc.) …
}

// --- Funciones auxiliares ---
inline bool isLeftPressed()  { return debLeft.read()  == LOW; }
inline bool isRightPressed() { return debRight.read() == LOW; }
