#include <Arduino.h>
#include <ModbusMaster.h>

/**********************************************************************
   Teensy 4.1 + XT-S1 Minimal Code
   --------------------------------
   - ModbusMaster library to poll some registers & detect the sensor.
   - Sensor auto-sends 9-byte frames at 115200, which we parse.
   - Apply optional Kalman-like filter + custom linear calibration.
**********************************************************************/

// Create a ModbusMaster instance
ModbusMaster master;

// Optional "Kalman-like" filter settings
bool     filters_klm_on  = true; 
uint16_t klm_factor      = 300;   // Weight factor
uint16_t klm_threshold   = 300;   // Threshold difference
unsigned long last_time  = 0;     
uint16_t last_distance   = 0;

//------------------------------------------------------------------------------
/** 
 * @brief Kalman-like smoothing: If new distance is close to old distance,
 *        blend them. 
 *
 * @param [in,out] distance  The distance value to be filtered (in some units).
 */
void doKlmFilter(uint16_t & distance)
{
  if (!filters_klm_on) return;

  unsigned long currentTime = millis();
  bool bfilterstart = false;
  if (abs((long)currentTime - (long)last_time) < 300) {
    bfilterstart = true;
  }
  last_time = currentTime;

  if (distance < 64000 && last_distance < 64000 && bfilterstart)
  {
    int diff = (int)distance - (int)last_distance;
    if (abs(diff) < klm_threshold)
    {
      uint32_t result = (((uint32_t)distance * klm_factor)
                       + ((uint32_t)last_distance * (1000 - klm_factor))) / 1000;
      distance = (uint16_t)result;
    }
  }
  last_distance = distance;
}

//------------------------------------------------------------------------------
/**
 * @brief  Simple linear calibration to convert raw sensor value → mm.
 *         Based on your measured points: 
 *         (Raw=190 → 70 mm), (Raw=240 → 150 mm).
 *
 * @param  rawVal  The sensor's raw 16-bit distance reading.
 * @return Calibrated distance in millimeters (float).
 */
float calibratedDistanceMm(uint16_t rawVal)
{
  // distance_mm = 1.6 * rawVal - 234
  return 1.6f * rawVal - 234.0f;
}

//------------------------------------------------------------------------------
/**
 * @brief Reconfigure sensor by writing single registers:
 *        - (0)   -> 0
 *        - (61)  -> 1
 *        - (66)  -> 200
 *        - (3)   -> 1  (start measuring)
 */
void recfgsensor()
{
  master.writeSingleRegister(0,   0);
  master.writeSingleRegister(61,  0x0001);
  master.writeSingleRegister(66,  200);
  master.writeSingleRegister(3,   0x0001);
}

//------------------------------------------------------------------------------
/**
 * @brief Attempt to read 4 input registers at address 22 to see if sensor responds.
 * @return true if successful, false if no reply.
 */
bool checkConnect()
{
  uint8_t result = master.readInputRegisters(22, 4);
  if (result == master.ku8MBSuccess)
  {
    // (Optional) Print them for debug
    Serial.println("checkConnect(): Sensor replied with these regs:");
    for (int i = 0; i < 4; i++) {
      uint16_t val = master.getResponseBuffer(i);
      Serial.print("  Reg[");
      Serial.print(22 + i);
      Serial.print("] = ");
      Serial.println(val);
    }
    return true;
  }
  return false;
}

//------------------------------------------------------------------------------
bool isConnected    = false;
uint16_t timeout_count = 0;

//------------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  delay(1000);
  Serial.println("Teensy 4.1 + XT-S1 (Modbus) Minimal Example");
  
  // 1) Initialize hardware Serial1 @115200 for the sensor
  Serial1.begin(115200, SERIAL_8N1);
  delay(100);

  // 2) Set up ModbusMaster (slave=1) on Serial1
  master.begin(1, Serial1);

  // Start trying to connect
  Serial.println("Attempting to connect to sensor...");
}

//------------------------------------------------------------------------------
void loop()
{
  // If not yet connected, try reading some input registers to confirm sensor presence
  if (!isConnected)
  {
    if (checkConnect()) {
      isConnected = true;
      timeout_count = 0;
      recfgsensor();
      Serial.println("Connected. Sensor reconfigured.");
    }
  }
  else
  {
    // Already "connected" => sensor presumably pushing 9-byte frames
    if (Serial1.available())
    {
      timeout_count = 0;
      delay(1); // Let more bytes arrive to form a frame

      uint8_t data[10];
      int i = 0;
      // Read up to 9 bytes (the known frame length from your example)
      while (Serial1.available() && i < 9) {
        data[i] = Serial1.read();
        i++;
      }

      // If we got at least 9 bytes, parse them
      if (i >= 9)
      {
        // data[3]<<8 | data[4] => raw distance
        uint16_t rawDist = (uint16_t)((data[3] << 8) | data[4]);

        // Print raw for debug
        Serial.print("Raw distance: ");
        Serial.println(rawDist);

        // (Optional) Kalman-like filter on rawDist
        doKlmFilter(rawDist);

        // Convert rawDist -> mm
        float distanceMm = calibratedDistanceMm(rawDist);

        if (distanceMm < 0) {
          Serial.println("Distance < 0 (too close?), ignoring...");
        } else if (distanceMm >= 64000.0f) {
          Serial.println("Too Far (>=64m?), ignoring...");
        } else {
          Serial.print("Calibrated distance: ");
          Serial.print(distanceMm);
          Serial.println(" mm");

          // Also show in cm
          float distanceCm = distanceMm / 10.0f;
          Serial.print(" => ");
          Serial.print(distanceCm, 1);
          Serial.println(" cm");
        }
        Serial.println();
      }
    }
    else
    {
      // No data from sensor this loop
      timeout_count++;
      if (timeout_count > 20) // ~200 ms of no data => disconnected?
      {
        timeout_count = 0;
        isConnected = false;
        Serial.println("Disconnected (no data). Will retry...");
      }
    }
  }

  delay(10);
}
