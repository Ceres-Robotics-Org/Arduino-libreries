#include <Wire.h>
#include <Adafruit_LIS3MDL.h>
#include <Adafruit_LSM6DS33.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// --- PASO 1: Configuración del Bus I2C ---
// DESCOMENTA SOLAMENTE UNA de las siguientes líneas, la que corresponda
// a los pines que ESTÁS USANDO en tu Teensy 4.1 para conectar el sensor.

// Opción A: Si usas pines 18 (SDA) y 19 (SCL)
#define USER_WIRE_BUS Wire

// Opción B: Si usas pines 24 (SDA) y 25 (SCL)
// #define USER_WIRE_BUS Wire1

// Opción C: Si usas pines 17 (SDA) y 16 (SCL)
// #define USER_WIRE_BUS Wire2

// Si no descomentas ninguna, el código intentará usar 'Wire' por defecto más adelante.
// ¡Es mejor ser explícito!

#if defined(USER_WIRE_BUS)
  TwoWire *i2c_bus = &USER_WIRE_BUS;
  // Para depuración, identifica qué objeto Wire es USER_WIRE_BUS
  #if USER_WIRE_BUS == Wire
    const char* bus_name = "Wire (I2C0 - Pines 18,19)";
  #elif USER_WIRE_BUS == Wire1
    const char* bus_name = "Wire1 (I2C1 - Pines 24,25)";
  #elif USER_WIRE_BUS == Wire2
    const char* bus_name = "Wire2 (I2C2 - Pines 17,16)";
  #else
    const char* bus_name = "Otro Bus I2C (verificar definición)";
  #endif
#else
  // Si no se define USER_WIRE_BUS, usar Wire (I2C0) por defecto.
  // Esto es para asegurar que compile, pero es mejor que definas explícitamente.
  TwoWire *i2c_bus = &Wire;
  const char* bus_name = "Wire (I2C0 - Pines 18,19 POR DEFECTO)";
  // Es altamente recomendable que descomentes una de las opciones de USER_WIRE_BUS arriba.
#endif


// --- Direcciones I2C (Confirmadas por ti) ---
#define LIS3MDL_TARGET_ADDRESS  0x1E
#define LSM6DS33_TARGET_ADDRESS 0x6B

// --- Instancias de los Sensores ---
Adafruit_LIS3MDL lis3mdl;
Adafruit_LSM6DS33 lsm6ds33;

// ... (El resto de las variables de calibración, declinación, etc., permanecen igual) ...
// --- Variables de Calibración del Magnetómetro ---
float mag_offset_x = -35.7571; // Ejemplo, ajusta después de calibrar
float mag_offset_y = -3.8804; // Ejemplo
float mag_offset_z = 0.2704; // Ejemplo
float mag_scale_x = 1.0;    // Ejemplo
float mag_scale_y = 1.2349;   // Ejemplo
float mag_scale_z = 0.9623;   // Ejemplo

// --- Variables de Calibración del Acelerómetro (Offsets) ---
float accel_offset_x = 0.05; // Ejemplo
float accel_offset_y = -0.02; // Ejemplo
float accel_offset_z = 0.10;  // Ejemplo

// --- Declinación Magnética ---
float magnetic_declination_radians = 10.5 * M_PI / 180.0; // Cedar City, UT (aprox. Mayo 2025)

// --- Variables para el procedimiento de calibración ---
bool RUNCALIBRATION = false; // Cambia a 'true' para calibrar
float mag_min_x = 1e9, mag_max_x = -1e9;
float mag_min_y = 1e9, mag_max_y = -1e9;
float mag_min_z = 1e9, mag_max_z = -1e9;
unsigned long calibration_start_time;
const unsigned long CALIBRATION_DURATION_MS = 30000;


void setup() {
  Serial.begin(115200);
  // No esperes indefinidamente por el Serial si el Teensy va a correr sin PC.
  // Puedes poner un timeout:
  // unsigned long serial_timeout = millis();
  // while (!Serial && (millis() - serial_timeout < 3000)) { delay(10); }
  delay(2000); // Pausa para estabilización y para que abras el monitor serie.

  Serial.println("-----------------------------------------------");
  Serial.println("Iniciando AltIMU-10 v5 Heading Demo V3");
  Serial.print("Usando bus I2C: "); Serial.println(bus_name);
  Serial.print("Dirección LIS3MDL (Magnetómetro) objetivo: 0x"); Serial.println(LIS3MDL_TARGET_ADDRESS, HEX);
  Serial.print("Dirección LSM6DS33 (Acel/Giro) objetivo: 0x"); Serial.println(LSM6DS33_TARGET_ADDRESS, HEX);
  Serial.println("-----------------------------------------------");


  // Iniciar I2C en el bus seleccionado
  i2c_bus->begin();
  delay(250); // Pequeña pausa después de iniciar el bus. Algunas veces ayuda.

  // Inicializar Magnetómetro (LIS3MDL)
  Serial.print("Iniciando LIS3MDL...");
  if (!lis3mdl.begin_I2C(LIS3MDL_TARGET_ADDRESS, i2c_bus)) {
    Serial.println(" ¡FALLÓ!");
    Serial.println("Error al iniciar LIS3MDL. Verifica:");
    Serial.println("  1. Que los pines SDA/SCL del sensor estén conectados a los pines del bus I2C seleccionado arriba.");
    Serial.println("  2. Cableado (continuidad, sin cortos, VCC a 3.3V, GND a GND).");
    Serial.println("  3. Que el sensor AltIMU-10 v5 esté alimentado correctamente.");
    Serial.println("  4. Si hay otros dispositivos I2C, asegúrate de que no haya conflictos de dirección o problemas de bus.");
    while (1) { delay(100); } // Detener aquí
  }
  Serial.println(" ¡OK!");
  lis3mdl.setPerformanceMode(LIS3MDL_MEDIUMMODE);
  lis3mdl.setOperationMode(LIS3MDL_CONTINUOUSMODE);
  lis3mdl.setDataRate(LIS3MDL_DATARATE_155_HZ);
  lis3mdl.setRange(LIS3MDL_RANGE_4_GAUSS);

  // Inicializar Acelerómetro/Giroscopio (LSM6DS33)
  Serial.print("Iniciando LSM6DS33...");
  if (!lsm6ds33.begin_I2C(LSM6DS33_TARGET_ADDRESS, i2c_bus)) {
    Serial.println(" ¡FALLÓ!");
    Serial.println("Error al iniciar LSM6DS33. Verifica conexiones y bus I2C.");
    while (1) { delay(100); } // Detener aquí
  }
  Serial.println(" ¡OK!");
  lsm6ds33.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
  lsm6ds33.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS);
  lsm6ds33.setAccelDataRate(LSM6DS_RATE_104_HZ);
  lsm6ds33.setGyroDataRate(LSM6DS_RATE_104_HZ);

  Serial.println("Ambos sensores inicializados correctamente.");
  Serial.println("-----------------------------------------------");


  if (RUNCALIBRATION) {
    calibrateMagnetometer();
  } else {
    Serial.println("Usando valores de calibración predefinidos.");
    Serial.print("Mag Offset X: "); Serial.println(mag_offset_x);
    Serial.print("Mag Offset Y: "); Serial.println(mag_offset_y);
    Serial.print("Mag Offset Z: "); Serial.println(mag_offset_z);
    Serial.print("Mag Scale X: "); Serial.println(mag_scale_x);
    Serial.print("Mag Scale Y: "); Serial.println(mag_scale_y);
    Serial.print("Mag Scale Z: "); Serial.println(mag_scale_z);
    Serial.println("-----------------------------------------------");
  }
  delay(1000);
}

void loop() {
  sensors_event_t accel_event;
  sensors_event_t gyro_event; // No usado directamente para heading, pero se lee
  sensors_event_t mag_event;

  // Leer datos del acelerómetro y giroscopio
  if (!lsm6ds33.getEvent(&accel_event, &gyro_event, &mag_event)) { // mag_event de lsm6ds33 no se usa para LIS3MDL
      Serial.println("Error al leer LSM6DS33");
      delay(1000);
      return;
  }
  
  // Leer datos del magnetómetro LIS3MDL
  if(!lis3mdl.getEvent(&mag_event)) {
      Serial.println("Error al leer LIS3MDL");
      delay(1000);
      return;
  }

  // Aplicar calibración al acelerómetro (offset)
  float ax = accel_event.acceleration.x - accel_offset_x;
  float ay = accel_event.acceleration.y - accel_offset_y;
  float az = accel_event.acceleration.z - accel_offset_z;

  // Normalizar vector del acelerómetro (opcional pero bueno para consistencia si g varía)
  // float norm_accel = sqrt(ax*ax + ay*ay + az*az);
  // if (norm_accel > 0.01) { // Evitar división por cero
  //   ax /= norm_accel;
  //   ay /= norm_accel;
  //   az /= norm_accel;
  // }


  // Aplicar calibración al magnetómetro
  float mx = mag_event.magnetic.x - mag_offset_x;
  float my = mag_event.magnetic.y - mag_offset_y;
  float mz = mag_event.magnetic.z - mag_offset_z;

  mx *= mag_scale_x;
  my *= mag_scale_y;
  mz *= mag_scale_z;

  // Compensación de Inclinación (Tilt Compensation)
  // Roll: rotación alrededor del eje X del sensor
  // Pitch: rotación alrededor del eje Y del sensor
  float roll = atan2(ay, az);
  float pitch = atan2(-ax, sqrt(ay * ay + az * az));
  // Nota: Si ax, ay, az fueron normalizados, la expresión de pitch puede simplificarse a:
  // float pitch = asin(-ax); // si ax está en el rango [-1, 1]

  // Compensar lecturas del magnetómetro
  float mag_x_comp = mx * cos(pitch) + my * sin(roll) * sin(pitch) + mz * cos(roll) * sin(pitch);
  float mag_y_comp = my * cos(roll) - mz * sin(roll);
  
  float heading_rad = atan2(mag_y_comp, mag_x_comp);
  heading_rad += magnetic_declination_radians;

  if (heading_rad < 0) {
    heading_rad += 2 * M_PI;
  }
  if (heading_rad >= 2 * M_PI) { // Usar >= para cubrir el caso exacto de 2*PI
    heading_rad -= 2 * M_PI;
  }
  float heading_deg = heading_rad * 180.0 / M_PI;

  Serial.print("Heading (Norte Verdadero): "); Serial.print(heading_deg, 2); Serial.println(" deg");
  // Serial.print("Roll: "); Serial.print(roll * 180/M_PI, 1);
  // Serial.print(" Pitch: "); Serial.println(pitch * 180/M_PI, 1);
  // Serial.println("------------------------------------");

  delay(250);
}

// La función calibrateMagnetometer() permanece igual que en la versión anterior.
// Solo asegúrate de que use `lis3mdl.getEvent(&event)` y maneje errores.
void calibrateMagnetometer() {
  Serial.println("\n--- Inicio de Calibración del Magnetómetro ---");
  Serial.print("Mueve el sensor lentamente en todas las orientaciones posibles durante ");
  Serial.print(CALIBRATION_DURATION_MS / 1000);
  Serial.println(" segundos.");
  Serial.println("Mantén el sensor alejado de metales y campos magnéticos.");
  Serial.println("Intenta dibujar figuras de '8' en el aire en los 3 planos.");

  calibration_start_time = millis();
  unsigned long last_print_time = 0;

  // Reiniciar min/max para la calibración
  mag_min_x = 1e9; mag_max_x = -1e9;
  mag_min_y = 1e9; mag_max_y = -1e9;
  mag_min_z = 1e9; mag_max_z = -1e9;

  sensors_event_t event_mag_cal; // Variable local para la calibración

  while (millis() - calibration_start_time < CALIBRATION_DURATION_MS) {
    if (lis3mdl.getEvent(&event_mag_cal)) { // Solo procesar si la lectura es exitosa
        if (event_mag_cal.magnetic.x < mag_min_x) mag_min_x = event_mag_cal.magnetic.x;
        if (event_mag_cal.magnetic.x > mag_max_x) mag_max_x = event_mag_cal.magnetic.x;

        if (event_mag_cal.magnetic.y < mag_min_y) mag_min_y = event_mag_cal.magnetic.y;
        if (event_mag_cal.magnetic.y > mag_max_y) mag_max_y = event_mag_cal.magnetic.y;

        if (event_mag_cal.magnetic.z < mag_min_z) mag_min_z = event_mag_cal.magnetic.z;
        if (event_mag_cal.magnetic.z > mag_max_z) mag_max_z = event_mag_cal.magnetic.z;
    } else {
        Serial.println("Error leyendo LIS3MDL durante calibración");
    }

    if (millis() - last_print_time > 500) { // Imprimir cada 0.5 segundos
      Serial.print("Calibrando... ");
      Serial.print("X: ("); Serial.print(event_mag_cal.magnetic.x,1); Serial.print(" | "); Serial.print(mag_min_x,1); Serial.print("/"); Serial.print(mag_max_x,1); Serial.print(") ");
      Serial.print("Y: ("); Serial.print(event_mag_cal.magnetic.y,1); Serial.print(" | "); Serial.print(mag_min_y,1); Serial.print("/"); Serial.print(mag_max_y,1); Serial.print(") ");
      Serial.print("Z: ("); Serial.print(event_mag_cal.magnetic.z,1); Serial.print(" | "); Serial.print(mag_min_z,1); Serial.print("/"); Serial.print(mag_max_z,1); Serial.println(")");
      Serial.print("Tiempo restante: "); Serial.print((CALIBRATION_DURATION_MS - (millis() - calibration_start_time)) / 1000); Serial.println("s");
      last_print_time = millis();
    }
    delay(50); // Leer a una frecuencia razonable
  }

  Serial.println("\n--- Calibración del Magnetómetro Completada ---");

  if (mag_max_x <= mag_min_x || mag_max_y <= mag_min_y || mag_max_z <= mag_min_z || mag_max_x == -1e9) {
    Serial.println("**********************************************************************************");
    Serial.println("ERROR EN CALIBRACIÓN: Rango inválido o no se leyeron datos del magnetómetro.");
    Serial.println("Los valores de calibración NO serán actualizados. Verifica el sensor y la conexión.");
    Serial.println("Asegúrate de mover el sensor en todas las direcciones durante la calibración.");
    Serial.println("**********************************************************************************");
    // No actualices los offsets/scales si la calibración falló, mantén los anteriores o los de ejemplo.
  } else {
    mag_offset_x = (mag_max_x + mag_min_x) / 2.0f;
    mag_offset_y = (mag_max_y + mag_min_y) / 2.0f;
    mag_offset_z = (mag_max_z + mag_min_z) / 2.0f;

    float avg_delta_x = (mag_max_x - mag_min_x) / 2.0f;
    float avg_delta_y = (mag_max_y - mag_min_y) / 2.0f;
    float avg_delta_z = (mag_max_z - mag_min_z) / 2.0f;

    // Evitar división por cero o valores muy pequeños que disparen las escalas
    const float MIN_DELTA = 0.1f; // Umbral mínimo para considerar un delta válido
    mag_scale_x = 1.0f; // Referencia
    if (fabs(avg_delta_y) < MIN_DELTA) {
        Serial.println("Advertencia: Rango en Y muy pequeño durante calibración de soft-iron. Usando escala Y = 1.0.");
        mag_scale_y = 1.0f;
    } else {
        mag_scale_y = avg_delta_x / avg_delta_y;
    }
    if (fabs(avg_delta_z) < MIN_DELTA) {
        Serial.println("Advertencia: Rango en Z muy pequeño durante calibración de soft-iron. Usando escala Z = 1.0.");
        mag_scale_z = 1.0f;
    } else {
        mag_scale_z = avg_delta_x / avg_delta_z;
    }
    Serial.println("Nuevos valores de calibración calculados y aplicados:");
  }

  Serial.println("Valores de Hard-Iron Offset:");
  Serial.print("mag_offset_x = "); Serial.print(mag_offset_x, 4); Serial.println(";");
  Serial.print("mag_offset_y = "); Serial.print(mag_offset_y, 4); Serial.println(";");
  Serial.print("mag_offset_z = "); Serial.print(mag_offset_z, 4); Serial.println(";");

  Serial.println("\nValores de Soft-Iron Scale (simplificado):");
  Serial.print("mag_scale_x = "); Serial.print(mag_scale_x, 4); Serial.println(";");
  Serial.print("mag_scale_y = "); Serial.print(mag_scale_y, 4); Serial.println(";");
  Serial.print("mag_scale_z = "); Serial.print(mag_scale_z, 4); Serial.println(";");

  Serial.println("\nCOPIA estos valores actualizados en la sección de variables al inicio del código");
  Serial.println("y cambia 'RUNCALIBRATION' a 'false' para usarlos en futuras ejecuciones.");
  Serial.println("-----------------------------------------------");
  RUNCALIBRATION = false; // Evita que se ejecute de nuevo a menos que se reinicie y la variable sea true
}