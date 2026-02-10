#include <Wire.h>
#include <Servo.h>

struct MPUData {
  int16_t AcX, AcY, AcZ, GyX, GyY, GyZ;
};

const int MPU = 0x68;
Servo servoX, servoY, servoZ;  

float yawAngle = 0;           // Ângulo acumulado em graus
unsigned long lastTime = 0;   // Última medição em ms
float yawOffset = 0;          // Offset para calibrar

// Sensibilidade
const float SENS_X = 2.5;
const float SENS_Y = 2.5;
const float GYRO_SCALE = 131.0;  // Para ±250°/s

void setup() {
  Serial.begin(115200);
  Wire.begin();
  
  // Inicializar MPU6050
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0);     // Wake up
  Wire.endTransmission(true);
  
  // Configurar giroscópio para ±250°/s
  Wire.beginTransmission(MPU);
  Wire.write(0x1B);  // GYRO_CONFIG
  Wire.write(0x00);  // ±250°/s (000)
  Wire.endTransmission(true);
  
  // Configurar acelerômetro para ±2g
  Wire.beginTransmission(MPU);
  Wire.write(0x1C);  // ACCEL_CONFIG
  Wire.write(0x00);  // ±2g (000)
  Wire.endTransmission(true);
  
  // Inicializar servos
  // servoX.attach(9); // nao utilizado nesse exemplo, suporte de 2 eixos
  servoY.attach(10);
  servoZ.attach(9);  // Para Yaw
  
  // Posição inicial dos servos
  servoX.write(90);
  servoY.write(90);
  servoZ.write(90);
  
  // Calibrar giroscópio (coletar média inicial)
  calibrateGyro();
  
  lastTime = millis();
}

void loop() {
  // Ler dados completos
  MPUData data = readMPUData();
  
  // 1. Calcular tempo decorrido
  unsigned long currentTime = millis();
  float deltaTime = (currentTime - lastTime) / 1000.0;  // Converter para segundos
  lastTime = currentTime;
  
  // 2. Processar X e Y (acelerômetro - inclinação)
  float acx = (data.AcX / 16384.0) * SENS_X;
  float acy = (data.AcY / 16384.0) * SENS_Y;
  
  acx = constrain(acx, -SENS_X, SENS_X);
  acy = constrain(acy, -SENS_Y, SENS_Y) * -1; // inverti esse eixo para ficar de acordo com meu suporte dos servos
  
  int servoX_angle = map(acx * 100, -SENS_X * 100, SENS_X * 100, 0, 180);
  int servoY_angle = map(acy * 100, -SENS_Y * 100, SENS_Y * 100, 0, 90);
  
  // 3. Processar Z (giroscópio - rotação Yaw)
  // Velocidade angular em °/s (subtrair offset de calibração)
  float gyroZ_rate = (data.GyZ / GYRO_SCALE) - yawOffset;
  
  // Suavizar eixo Z
  if (abs(gyroZ_rate) < 0.5) {
    gyroZ_rate = 0;
  }
  
  // INTEGRAR: ângulo = velocidade × tempo
  yawAngle += gyroZ_rate * deltaTime;
  
  // Normalizar entre -180 e 180 graus
  if (yawAngle > 180) yawAngle -= 360;
  if (yawAngle < -180) yawAngle += 360;
  
  // Mapear Yaw para servo (centro em 90°)
  int servoZ_angle = 90 + (yawAngle * 0.5);  // *0.5 reduz sensibilidade
  servoZ_angle = constrain(servoZ_angle, 0, 180);
  
  // 4. Mover servos
  servoX.write(servoX_angle);
  servoY.write(servoY_angle);
  servoZ.write(servoZ_angle);
  
  // 5. Debug no Serial Monitor
  Serial.print("X:");
  Serial.print(servoX_angle);
  Serial.print(" Y:");
  Serial.print(servoY_angle);
  Serial.print(" Z(Yaw):");
  Serial.print(servoZ_angle);
  Serial.print(" | GyroZ:");
  Serial.print(gyroZ_rate, 1);
  Serial.print("°/s | Ang:");
  Serial.print(yawAngle, 1);
  Serial.println("°");
  
  delay(20);  // ~50Hz de atualização
}

MPUData readMPUData() {
  MPUData data;
  
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);  // Começar do ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);  // Ler todos os 14 bytes
  
  data.AcX = Wire.read() << 8 | Wire.read();
  data.AcY = Wire.read() << 8 | Wire.read();
  data.AcZ = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();  // Pular temperatura
  data.GyX = Wire.read() << 8 | Wire.read();
  data.GyY = Wire.read() << 8 | Wire.read();
  data.GyZ = Wire.read() << 8 | Wire.read();
  
  return data;
}

void calibrateGyro() {
  Serial.println("Calibrando giroscópio... NÃO MEXA O SENSOR!");
  delay(1000);
  
  float sum = 0;
  int samples = 100;
  
  for (int i = 0; i < samples; i++) {
    // Ler apenas giroscópio Z
    Wire.beginTransmission(MPU);
    Wire.write(0x47);  // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU, 2, true);
    
    int16_t GyZ = Wire.read() << 8 | Wire.read();
    sum += GyZ / GYRO_SCALE;  // Converter para °/s
    delay(10);
  }
  
  yawOffset = sum / samples;  // Média do drift
  Serial.print("Offset calibrado: ");
  Serial.print(yawOffset, 3);
  Serial.println(" °/s");
  Serial.println("Calibração concluída!");
  delay(500);
}