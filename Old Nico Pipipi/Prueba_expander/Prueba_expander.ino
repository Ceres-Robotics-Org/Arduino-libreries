#include <StepperControl.h>

// Inicialización del objeto StepperControl en los pines 2 y 3
StepperControl m1(2, 3);
StepperControl m2(4, 5);
StepperControl m3(6, 7);
StepperControl m4(8, 9);

// Variables para controlar el tiempo de impresión
unsigned long tiempoUltimaImpresion = 0; // Tiempo de la última impresión
const unsigned long intervaloImpresion = 200; // Intervalo de impresión en milisegundos (200 ms)

void setup() {
  // Iniciar comunicación serial a 9600 baudios
  Serial.begin(9600);
  
  // Iniciar el motor paso a paso
  m1.begin();
  m2.begin();
  m3.begin();
  m4.begin();
  
  // Esperar a que el Monitor Serial se conecte (opcional pero recomendado)
  while (!Serial) {
    ; // Espera a que se establezca la conexión serial
  }
  
  Serial.println("Inicio del programa.");
}

void loop() {
  // Establecer la siguiente posición a 45 grados
  Serial.println("Moviendo a 45 grados.");
  m1.set_next_pos(90.0);
  m2.set_next_pos(90.0);
  m3.set_next_pos(90.0);
  m4.set_next_pos(90.0);

  // Ciclo while para mover el motor hasta alcanzar aproximadamente 45 grados
  while ((90.0 - m1.get_pos()) >= 0.036) {
    m1.move();
    m2.move();
    m3.move();
    m4.move();
    
    // Obtener el tiempo actual
    unsigned long tiempoActual = millis();
    
    // Verificar si han pasado al menos 200 ms desde la última impresión
    if (tiempoActual - tiempoUltimaImpresion >= intervaloImpresion) {
      // Actualizar el tiempo de la última impresión
      tiempoUltimaImpresion = tiempoActual;
      
      // Imprimir la posición actual
      Serial.print("Posición actual de m1: ");
      Serial.print(m1.get_pos());
      Serial.println(" grados.");
    }
    
  }
  
  // Confirmar que se ha alcanzado la posición deseada
  Serial.println("Posición 90 grados alcanzada.");
  delay(1000);
  // Establecer la siguiente posición a -45 grados
  Serial.println("Moviendo a -90 grados.");
  m1.set_next_pos(-90.0);
  m2.set_next_pos(-90.0);
  m3.set_next_pos(-90.0);
  m4.set_next_pos(-90.0);

  // Reiniciar el tiempo de impresión para la siguiente fase
  tiempoUltimaImpresion = millis();

  // Ciclo while para mover el motor hasta alcanzar aproximadamente -45 grados
  while ((-90.0 - m1.get_pos()) <= -0.036) {
    m1.move();
    m2.move();
    m3.move();
    m4.move();
    
    // Obtener el tiempo actual
    unsigned long tiempoActual = millis();
    
    // Verificar si han pasado al menos 200 ms desde la última impresión
    if (tiempoActual - tiempoUltimaImpresion >= intervaloImpresion) {
      // Actualizar el tiempo de la última impresión
      tiempoUltimaImpresion = tiempoActual;
      
      // Imprimir la posición actual
      Serial.print("Posición actual de m1: ");
      Serial.print(m1.get_pos());
      Serial.println(" grados.");
    }
    
  }
  
  // Confirmar que se ha alcanzado la posición deseada
  Serial.println("Posición -90 grados alcanzada.");
  
  // Opcional: Añadir un retraso antes de la siguiente iteración del loop
  delay(1000); // 1 segundo
}
