#include "SensorManager.h"

SensorData Sensors; 

// ————————————— Sensores Modbus (Lidar) —————————————
ModbusMaster    masters[NUM_SENSORS];
HardwareSerial* sensorSerials[NUM_SENSORS] = { &Serial1, &Serial2, &Serial3 };
bool            isConnected[NUM_SENSORS]    = { false, false, false };
uint16_t        timeout_count[NUM_SENSORS]  = { 0, 0, 0 };

void initSensors() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorSerials[i]->begin(115200, SERIAL_8N1);
    masters[i].begin(1, *sensorSerials[i]);
  }
  Serial.println("Lidar Sensores (Modbus) inicializados.");
}

void recfgSensor(int idx) { // Placeholder from your code
  masters[idx].writeSingleRegister(0,  0);
  masters[idx].writeSingleRegister(61, 0x0001);
  masters[idx].writeSingleRegister(66, 200);
  masters[idx].writeSingleRegister(3,  0x0001);
}

bool checkConnect(int idx) { // Placeholder from your code
  return (masters[idx].readHoldingRegisters(0,1) == masters[idx].ku8MBSuccess);
}

void processSensors() {
  // Your existing Lidar processing logic (commented out in the provided code)
  /*
  for (int i = 0; i < NUM_SENSORS; i++) {
    // ...
  }
  */
}

// ————————————— GPS I2C (Wire1) con callbacks —————————————
SFE_UBLOX_GNSS      myGNSS;
UBX_NAV_PVT_data_t  pvtDataGps; // Renamed to avoid conflict if AltIMU had pvtData
UBX_NAV_ATT_data_t  attDataGps; // Renamed
UBX_NAV_HPPOSLLH_data_t hpDataGps; // Renamed
volatile bool       pvtGpsReady = false; // Renamed
volatile bool       attGpsReady = false; // Renamed
volatile bool       hpGpsReady  = false; // Renamed

void pvtCallback(UBX_NAV_PVT_data_t *d) { // Renamed callback
  pvtDataGps = *d; pvtGpsReady = true;
}
void attCallback(UBX_NAV_ATT_data_t *a) { // Renamed callback
  attDataGps = *a; attGpsReady = true;
}
void hpCallback(UBX_NAV_HPPOSLLH_data_t *h) { // Renamed callback
  hpDataGps = *h; hpGpsReady = true;
}

void initGPS() {
  Wire1.begin(); // GPS uses I2C Bus Wire1
  if (!myGNSS.begin(Wire1, UBLOX_I2C_ADDR)) { // Pass Wire1 explicitly
    Serial.println(F("GPS u-blox no detectado en I2C1 (Wire1)")); 
    // while(1); // Consider not halting if other sensors are critical
    return;
  }
  myGNSS.setI2COutput(COM_TYPE_UBX);
  myGNSS.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT);
  myGNSS.setNavigationFrequency(2); // 2 Hz
  myGNSS.setAutoPVTcallbackPtr(&pvtCallback);
  myGNSS.setAutoNAVATTcallbackPtr(&attCallback);
  myGNSS.setAutoHPPOSLLHcallbackPtr(&hpCallback);
  Serial.println("GPS (I2C1 - Wire1) inicializado con callbacks.");
}

void processGPS() {
  myGNSS.checkUblox();
  myGNSS.checkCallbacks();
  /*
  if (hpGpsReady) {
    Serial.printf("GPS HiRes Lat:%ld hp:%d  Lon:%ld hp:%d  Acc:%0.2fm\n",
      hpDataGps.lat,   hpDataGps.latHp,
      hpDataGps.lon,   hpDataGps.lonHp,
      ((float)hpDataGps.hAcc)/10000.0);
    hpGpsReady = false;
  }*/
  if (pvtGpsReady) {
    Sensors.lat = pvtDataGps.lat/1e7;
    Sensors.lon = pvtDataGps.lon/1e7;
    Sensors.alt = pvtDataGps.hMSL/1000.0;
    Sensors.updated = false;
    pvtGpsReady = false;
  }
  /*
  if (attGpsReady) {
    float r = attDataGps.roll    * 1e-5;
    float p = attDataGps.pitch   * 1e-5;
    float h = attDataGps.heading * 1e-5;
    Serial.printf("GPS Attitude Roll:%.2f  Pitch:%.2f  Heading:%.2f\n", r, p, h);
    attGpsReady = false;
  }*/
}


// ————————————— AltIMU-10 v5 (I2C0 - Wire) —————————————
Adafruit_LIS3MDL altimu_lis3mdl;
Adafruit_LSM6DS33 altimu_lsm6ds33;

// AltIMU I2C Addresses (confirmed by user)
#define ALTIMU_LIS3MDL_ADDRESS  0x1E
#define ALTIMU_LSM6DS33_ADDRESS 0x6B

// AltIMU Calibration Values (provided by user)
float altimu_mag_offset_x = -35.7571;
float altimu_mag_offset_y = -3.8804;
float altimu_mag_offset_z = 0.2704;
float altimu_mag_scale_x = 1.0;
float altimu_mag_scale_y = 1.2349;
float altimu_mag_scale_z = 0.9623;

float altimu_accel_offset_x = 0.05;
float altimu_accel_offset_y = -0.02;
float altimu_accel_offset_z = 0.10;

// Cedar City, UT (approx. Mayo 2025)
float altimu_magnetic_declination_radians = 10.5 * M_PI / 180.0; 

void initAltIMU() {
  Wire.begin(); // AltIMU uses I2C Bus Wire (Wire0)
  delay(250);   // Pause after I2C bus init

  Serial.println("Iniciando AltIMU-10 v5 (I2C0 - Wire)...");

  // Initialize Magnetometer (LIS3MDL)
  Serial.print("  Iniciando LIS3MDL (Magnetómetro)...");
  if (!altimu_lis3mdl.begin_I2C(ALTIMU_LIS3MDL_ADDRESS, &Wire)) {
    Serial.println(" ¡FALLÓ!");
    Serial.println("    Error al iniciar LIS3MDL. Verifica conexiones en Wire0 (pines 18/19).");
    return; // Do not halt everything, just skip AltIMU
  }
  Serial.println(" ¡OK!");
  altimu_lis3mdl.setPerformanceMode(LIS3MDL_MEDIUMMODE);
  altimu_lis3mdl.setOperationMode(LIS3MDL_CONTINUOUSMODE);
  altimu_lis3mdl.setDataRate(LIS3MDL_DATARATE_155_HZ);
  altimu_lis3mdl.setRange(LIS3MDL_RANGE_4_GAUSS);

  // Initialize Accelerometer/Gyroscope (LSM6DS33)
  Serial.print("  Iniciando LSM6DS33 (Acelerómetro/Giroscopio)...");
  if (!altimu_lsm6ds33.begin_I2C(ALTIMU_LSM6DS33_ADDRESS, &Wire)) {
    Serial.println(" ¡FALLÓ!");
    Serial.println("    Error al iniciar LSM6DS33. Verifica conexiones en Wire0 (pines 18/19).");
    return;
  }
  Serial.println(" ¡OK!");
  altimu_lsm6ds33.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
  altimu_lsm6ds33.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS); // Gyro not used for heading here, but init
  altimu_lsm6ds33.setAccelDataRate(LSM6DS_RATE_104_HZ);
  altimu_lsm6ds33.setGyroDataRate(LSM6DS_RATE_104_HZ);

  Serial.println("AltIMU-10 v5 inicializado correctamente en I2C0 (Wire).");
  Serial.println("  Usando valores de calibración predefinidos.");
}

void processAltIMU() {
  sensors_event_t accel_event;
  sensors_event_t gyro_event; // Read but not directly used for heading in this simplified version
  sensors_event_t mag_event;

  // Read data from LSM6DS33 (Accelerometer/Gyroscope)
  if (!altimu_lsm6ds33.getEvent(&accel_event, &gyro_event, &mag_event)) {
    Serial.println("Error al leer datos del LSM6DS33 (AltIMU).");
    return;
  }
  
  // Read data from LIS3MDL (Magnetometer)
  if(!altimu_lis3mdl.getEvent(&mag_event)) {
    Serial.println("Error al leer datos del LIS3MDL (AltIMU).");
    return;
  }

  // Apply accelerometer calibration (offsets)
  float ax = accel_event.acceleration.x - altimu_accel_offset_x;
  float ay = accel_event.acceleration.y - altimu_accel_offset_y;
  float az = accel_event.acceleration.z - altimu_accel_offset_z;

  // Apply magnetometer calibration (hard-iron and soft-iron)
  float mx = mag_event.magnetic.x - altimu_mag_offset_x;
  float my = mag_event.magnetic.y - altimu_mag_offset_y;
  float mz = mag_event.magnetic.z - altimu_mag_offset_z;

  mx *= altimu_mag_scale_x;
  my *= altimu_mag_scale_y;
  mz *= altimu_mag_scale_z;

  // Tilt Compensation
  float roll = atan2(ay, az);
  float pitch = atan2(-ax, sqrt(ay * ay + az * az));

  // Compensate magnetometer readings for tilt
  float mag_x_comp = mx * cos(pitch) + my * sin(roll) * sin(pitch) + mz * cos(roll) * sin(pitch);
  float mag_y_comp = my * cos(roll) - mz * sin(roll);
  
  // Calculate heading
  float heading_rad = atan2(mag_y_comp, mag_x_comp);

  // Apply magnetic declination to get True North
  heading_rad += altimu_magnetic_declination_radians;

  // Normalize heading to the range [0, 2*PI) radians
  if (heading_rad < 0) {
    heading_rad += 2 * M_PI;
  }
  if (heading_rad >= 2 * M_PI) { // Use >= to cover the case of exactly 2*PI
    heading_rad -= 2 * M_PI;
  }

  // Convert heading to degrees (0-360)
  float heading_deg = heading_rad * 180.0 / M_PI;

  Sensors.heading = roundToDecimals(heading_deg, 2);
}