/*
  MinIMU-9-Arduino-AHRS
  Pololu MinIMU-9 + Arduino AHRS (Attitude and Heading Reference System)
  
  Simplified single-file version with one-time calibration and
  continuous Yaw, Pitch, Roll output.
  
  Libraries required:
  - LSM6 (https://github.com/pololu/lsm6-arduino)
  - LIS3MDL (https://github.com/pololu/lis3mdl-arduino)

  This code is based on the Pololu MinIMU-9-Arduino-AHRS project,
  which is licensed under the GNU Lesser General Public License v3.
  See <http://www.gnu.org/licenses/> for details.

*/

// Uncomment for MinIMU-9 v5 or AltIMU-10 v5 boards
// #define IMU_V5

// ----------------------------------------------------------------------------
// AXIS DEFINITION
// ----------------------------------------------------------------------------
// By default:
//   X axis = Forward
//   Y axis = Right
//   Z axis = Down
// Positive pitch: nose up
// Positive roll:  right wing down
// Positive yaw:   clockwise (viewed from above)
int SENSOR_SIGN[9] = { 1,  1,  1,  -1, -1, -1,  1,  1,  1}; 
// If needed, you can switch to other definitions or reassign these signs.

// ----------------------------------------------------------------------------
// INCLUDES & DEFINES
// ----------------------------------------------------------------------------
#include <Wire.h>
#include <LSM6.h>
#include <LIS3MDL.h>

// For the Pololu IMU, 1 g ≈ 256 at 8 g sensitivity
#define GRAVITY 256  

#define ToRad(x) ((x) * 0.01745329252)  // *pi/180
#define ToDeg(x) ((x) * 57.2957795131)  // *180/pi

// Gyro: 2000 dps full scale -> 70 mdps/digit -> 0.07 dps/LSB
#define Gyro_Gain_X 0.07
#define Gyro_Gain_Y 0.07
#define Gyro_Gain_Z 0.07
#define Gyro_Scaled_X(x) ( (x) * ToRad(Gyro_Gain_X) )
#define Gyro_Scaled_Y(x) ( (x) * ToRad(Gyro_Gain_Y) )
#define Gyro_Scaled_Z(x) ( (x) * ToRad(Gyro_Gain_Z) )

// Magnetometer calibration range:
#define M_X_MIN -1000
#define M_Y_MIN -1000
#define M_Z_MIN -1000
#define M_X_MAX +1000
#define M_Y_MAX +1000
#define M_Z_MAX +1000

// DCM filter gains
#define Kp_ROLLPITCH 0.02
#define Ki_ROLLPITCH 0.00002
#define Kp_YAW       1.2
#define Ki_YAW       0.00002

// ----------------------------------------------------------------------------
// GLOBALS
// ----------------------------------------------------------------------------
LSM6 gyro_acc;
LIS3MDL mag;

float G_Dt = 0.02;  // Loop integration time (50 Hz by default)
long  timer = 0, timer_old = 0;

int   AN[6];                // Gyro and accelerometer raw data
int   AN_OFFSET[6] = {0};   // Offsets for the sensors

int   gyro_x, gyro_y, gyro_z;
int   accel_x, accel_y, accel_z;
int   magnetom_x, magnetom_y, magnetom_z;

float c_magnetom_x, c_magnetom_y, c_magnetom_z;
float MAG_Heading;

// Accel & Gyro vectors
float Accel_Vector[3] = {0,0,0};
float Gyro_Vector[3]  = {0,0,0};
float Omega_Vector[3] = {0,0,0};
float Omega_P[3]      = {0,0,0};
float Omega_I[3]      = {0,0,0};
float Omega[3]        = {0,0,0};

// Yaw, Pitch, Roll
float roll, pitch, yaw;

float errorRollPitch[3] = {0,0,0};
float errorYaw[3]       = {0,0,0};

unsigned int counter = 0;

// Direction Cosine Matrix
float DCM_Matrix[3][3] = {
  {1,0,0},
  {0,1,0},
  {0,0,1}
};

float Update_Matrix[3][3]    = {{0,0,0},{0,0,0},{0,0,0}};
float Temporary_Matrix[3][3] = {{0,0,0},{0,0,0},{0,0,0}};

// ----------------------------------------------------------------------------
// SETUP
// ----------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  Wire.begin();

  // Print a simple header:
  Serial.println("Pololu MinIMU-9 + Arduino AHRS (Simplified)");
  delay(1500);

  // Initialize sensors:
  Accel_Init();
  Compass_Init();
  Gyro_Init();

  // Gather offsets (simple calibration) by averaging readings:
  for(int i=0; i<32; i++)
  {
    Read_Gyro();
    Read_Accel();
    for(int j=0; j<6; j++)
      AN_OFFSET[j] += AN[j];
    delay(20);
  }
  for(int j=0; j<6; j++)
    AN_OFFSET[j] /= 32;

  // Adjust Z offset so that at rest we measure ~1g:
  AN_OFFSET[5] -= GRAVITY * SENSOR_SIGN[5];

  // Let the user see offsets (optional):
  Serial.println("Calibration Offsets:");
  for(int j=0; j<6; j++)
    Serial.println(AN_OFFSET[j]);
  delay(2000);

  // Initialize timing:
  timer = millis();
}

// ----------------------------------------------------------------------------
// MAIN LOOP
// ----------------------------------------------------------------------------
void loop()
{
  // Run at ~50Hz:
  if(millis() - timer >= 20)  
  {
    timer_old = timer;
    timer     = millis();
    // Compute actual delta time
    if(timer > timer_old)
    {
      G_Dt = (timer - timer_old) / 1000.0; 
      if(G_Dt > 0.2) // skip large outliers
        G_Dt = 0;
    }
    else
      G_Dt = 0;

    // Read sensors:
    Read_Gyro();
    Read_Accel();

    // Read compass data at ~10 Hz:
    counter++;
    if(counter > 5)
    {
      counter = 0;
      Read_Compass();
      Compass_Heading();
    }

    // DCM algorithm update:
    Matrix_update();
    Normalize();
    Drift_correction();
    Euler_angles();

    // Print final angles:
    printAngles();
  }
}

// ----------------------------------------------------------------------------
// FUNCTIONS
// ----------------------------------------------------------------------------

void Gyro_Init()
{
  // Accel_Init() already calls gyro_acc.init() and enableDefault(),
  // so we just set the desired gyro config here (2000 dps, 104 Hz).
  gyro_acc.writeReg(LSM6::CTRL2_G, 0x4C); // 104 Hz, 2000 dps
}

void Read_Gyro()
{
  gyro_acc.readGyro();
  AN[0] = gyro_acc.g.x;
  AN[1] = gyro_acc.g.y;
  AN[2] = gyro_acc.g.z;

  gyro_x = SENSOR_SIGN[0] * (AN[0] - AN_OFFSET[0]);
  gyro_y = SENSOR_SIGN[1] * (AN[1] - AN_OFFSET[1]);
  gyro_z = SENSOR_SIGN[2] * (AN[2] - AN_OFFSET[2]);
}

void Accel_Init()
{
  gyro_acc.init();
  gyro_acc.enableDefault();
  // 8 g full scale, 52 Hz
  gyro_acc.writeReg(LSM6::CTRL1_XL, 0x3C); 
}

void Read_Accel()
{
  gyro_acc.readAcc();

  // Shift right 4 bits -> 1 g is about 256
  AN[3] = gyro_acc.a.x >> 4;
  AN[4] = gyro_acc.a.y >> 4;
  AN[5] = gyro_acc.a.z >> 4;

  accel_x = SENSOR_SIGN[3] * (AN[3] - AN_OFFSET[3]);
  accel_y = SENSOR_SIGN[4] * (AN[4] - AN_OFFSET[4]);
  accel_z = SENSOR_SIGN[5] * (AN[5] - AN_OFFSET[5]);
}

void Compass_Init()
{
  mag.init();
  mag.enableDefault();
}

void Read_Compass()
{
  mag.read();
  magnetom_x = SENSOR_SIGN[6] * mag.m.x;
  magnetom_y = SENSOR_SIGN[7] * mag.m.y;
  magnetom_z = SENSOR_SIGN[8] * mag.m.z;
}

void Compass_Heading()
{
  float cos_roll  = cos(roll);
  float sin_roll  = sin(roll);
  float cos_pitch = cos(pitch);
  float sin_pitch = sin(pitch);

  // Normalize magnetometer readings to [-0.5, +0.5]:
  c_magnetom_x = (float)(magnetom_x - SENSOR_SIGN[6]*M_X_MIN) 
                 / (M_X_MAX - M_X_MIN) - SENSOR_SIGN[6]*0.5;
  c_magnetom_y = (float)(magnetom_y - SENSOR_SIGN[7]*M_Y_MIN) 
                 / (M_Y_MAX - M_Y_MIN) - SENSOR_SIGN[7]*0.5;
  c_magnetom_z = (float)(magnetom_z - SENSOR_SIGN[8]*M_Z_MIN) 
                 / (M_Z_MAX - M_Z_MIN) - SENSOR_SIGN[8]*0.5;

  // Tilt compensation:
  float MAG_X = c_magnetom_x * cos_pitch
              + c_magnetom_y * sin_roll * sin_pitch
              + c_magnetom_z * cos_roll * sin_pitch;
  float MAG_Y = c_magnetom_y * cos_roll 
              - c_magnetom_z * sin_roll;

  // Magnetic heading:
  MAG_Heading = atan2(-MAG_Y, MAG_X);
}

// ----------------------------------------------------------------------------
// DCM FUNCTIONS
// ----------------------------------------------------------------------------

void Matrix_update()
{
  // Convert gyro ADC to angular velocity in rad/s:
  Gyro_Vector[0] = Gyro_Scaled_X(gyro_x);
  Gyro_Vector[1] = Gyro_Scaled_Y(gyro_y);
  Gyro_Vector[2] = Gyro_Scaled_Z(gyro_z);

  Accel_Vector[0] = accel_x;
  Accel_Vector[1] = accel_y;
  Accel_Vector[2] = accel_z;

  // Add integral + proportional terms
  Vector_Add(&Omega[0], &Gyro_Vector[0], &Omega_I[0]);
  Vector_Add(&Omega_Vector[0], &Omega[0], &Omega_P[0]);

  // Create the update matrix from the gyro outputs:
  Update_Matrix[0][0] = 0;
  Update_Matrix[0][1] = -G_Dt * Omega_Vector[2];
  Update_Matrix[0][2] =  G_Dt * Omega_Vector[1];
  Update_Matrix[1][0] =  G_Dt * Omega_Vector[2];
  Update_Matrix[1][1] = 0;
  Update_Matrix[1][2] = -G_Dt * Omega_Vector[0];
  Update_Matrix[2][0] = -G_Dt * Omega_Vector[1];
  Update_Matrix[2][1] =  G_Dt * Omega_Vector[0];
  Update_Matrix[2][2] = 0;

  // Apply the update to DCM_Matrix:
  Matrix_Multiply(DCM_Matrix, Update_Matrix, Temporary_Matrix);
  for(int x=0; x<3; x++)
    for(int y=0; y<3; y++)
      DCM_Matrix[x][y] += Temporary_Matrix[x][y];
}

void Normalize()
{
  float error = 0;
  float temporary[3][3];
  float renorm = 0;

  // Step 1: Compute error
  error = -Vector_Dot_Product(&DCM_Matrix[0][0], &DCM_Matrix[1][0]) * 0.5;

  // Step 2: Apply correction
  Vector_Scale(&temporary[0][0], &DCM_Matrix[1][0], error);
  Vector_Scale(&temporary[1][0], &DCM_Matrix[0][0], error);

  Vector_Add(&temporary[0][0], &temporary[0][0], &DCM_Matrix[0][0]);
  Vector_Add(&temporary[1][0], &temporary[1][0], &DCM_Matrix[1][0]);

  // Step 3: Recompute 3rd row as cross product:
  Vector_Cross_Product(&temporary[2][0], &temporary[0][0], &temporary[1][0]);

  // Step 4: Normalization
  renorm = 0.5 * (3 - Vector_Dot_Product(&temporary[0][0], &temporary[0][0]));
  Vector_Scale(&DCM_Matrix[0][0], &temporary[0][0], renorm);

  renorm = 0.5 * (3 - Vector_Dot_Product(&temporary[1][0], &temporary[1][0]));
  Vector_Scale(&DCM_Matrix[1][0], &temporary[1][0], renorm);

  renorm = 0.5 * (3 - Vector_Dot_Product(&temporary[2][0], &temporary[2][0]));
  Vector_Scale(&DCM_Matrix[2][0], &temporary[2][0], renorm);
}

void Drift_correction()
{
  float mag_heading_x, mag_heading_y;
  float errorCourse;
  
  // Accel magnitude, then scale to gravity
  float Accel_magnitude = sqrt(Accel_Vector[0]*Accel_Vector[0]
                             + Accel_Vector[1]*Accel_Vector[1]
                             + Accel_Vector[2]*Accel_Vector[2]) / GRAVITY;

  // Weight for accelerometer info: 1 at 1G, 0 near 0.5G or >1.5G
  float Accel_weight = constrain(1 - 2 * fabs(1 - Accel_magnitude), 0, 1);

  // Roll/Pitch correction (accelerometer):
  Vector_Cross_Product(&errorRollPitch[0], &Accel_Vector[0], &DCM_Matrix[2][0]);
  Vector_Scale(&Omega_P[0], &errorRollPitch[0], Kp_ROLLPITCH * Accel_weight);
  
  float Scaled_Omega_I[3];
  Vector_Scale(&Scaled_Omega_I[0], &errorRollPitch[0], Ki_ROLLPITCH * Accel_weight);
  Vector_Add(Omega_I, Omega_I, Scaled_Omega_I);

  // Yaw correction (magnetometer):
  mag_heading_x = cos(MAG_Heading);
  mag_heading_y = sin(MAG_Heading);
  errorCourse = (DCM_Matrix[0][0] * mag_heading_y)
              - (DCM_Matrix[1][0] * mag_heading_x);

  Vector_Scale(&errorYaw[0], &DCM_Matrix[2][0], errorCourse);
  
  Vector_Scale(&Scaled_Omega_I[0], &errorYaw[0], Ki_YAW);
  Vector_Add(Omega_I, Omega_I, Scaled_Omega_I);

  float Scaled_Omega_P[3];
  Vector_Scale(&Scaled_Omega_P[0], &errorYaw[0], Kp_YAW);
  Vector_Add(Omega_P, Omega_P, Scaled_Omega_P);
}

void Euler_angles()
{
  // pitch: rotation around Y, roll: rotation around X, yaw: rotation around Z
  pitch = -asin( DCM_Matrix[2][0] );
  roll  =  atan2( DCM_Matrix[2][1], DCM_Matrix[2][2] );
  yaw   =  atan2( DCM_Matrix[1][0], DCM_Matrix[0][0] );
}

// ----------------------------------------------------------------------------
// UTILITY FUNCTIONS
// ----------------------------------------------------------------------------

float Vector_Dot_Product(const float v1[3], const float v2[3])
{
  return v1[0]*v2[0] + v1[1]*v2[1] + v1[2]*v2[2];
}

void Vector_Cross_Product(float out[3], const float v1[3], const float v2[3])
{
  out[0] = v1[1]*v2[2] - v1[2]*v2[1];
  out[1] = v1[2]*v2[0] - v1[0]*v2[2];
  out[2] = v1[0]*v2[1] - v1[1]*v2[0];
}

void Vector_Scale(float out[3], const float in[3], float scale)
{
  out[0] = in[0] * scale;
  out[1] = in[1] * scale;
  out[2] = in[2] * scale;
}

void Vector_Add(float out[3], const float in1[3], const float in2[3])
{
  out[0] = in1[0] + in2[0];
  out[1] = in1[1] + in2[1];
  out[2] = in1[2] + in2[2];
}

void Matrix_Multiply(const float a[3][3], const float b[3][3], float out[3][3])
{
  for(int x=0; x<3; x++)
  {
    for(int y=0; y<3; y++)
    {
      out[x][y] = a[x][0]*b[0][y] + a[x][1]*b[1][y] + a[x][2]*b[2][y];
    }
  }
}

// ----------------------------------------------------------------------------
// PRINTING
// ----------------------------------------------------------------------------
void printAngles()
{
  Serial.print("Yaw: ");
  Serial.print(ToDeg(yaw));
  Serial.print("  Pitch: ");
  Serial.print(ToDeg(pitch));
  Serial.print("  Roll: ");
  Serial.println(ToDeg(roll));
}