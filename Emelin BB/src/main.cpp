#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>

// ============================================================
//  robot v01.0 - MODIFICADO: FUNCIÓN HOME (90°)
//  ESP32-C3 Super Mini + PCA9685 + 8x MG90S/SG90
// ============================================================

#define SERVICE_UUID            "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

const int PIN_SDA = 8;
const int PIN_SCL = 9;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
const int PCA_FREQ_HZ = 600;//200 original


// Canales servos
const int CH_CA = 0; const int CH_RA = 1;
const int CH_CB = 2; const int CH_RB = 3;
const int CH_CC = 4; const int CH_RC = 5;
const int CH_CD = 6; const int CH_RD = 7;

// Dirección servos
int DIR_CA = -1; int DIR_RA =  1;
int DIR_CB =  1; int DIR_RB = -1;
int DIR_CC =  1; int DIR_RC =  1;
int DIR_CD = -1; int DIR_RD = -1;

// Trim calibración
int TRIM_CA = 0; int TRIM_RA = 0;
int TRIM_CB = 0; int TRIM_RB = 0;
int TRIM_CC = 0; int TRIM_RC = 0;
int TRIM_CD = 0; int TRIM_RD = 0;

// Fases de marcha
const float FASE_A = 0.0f;
const float FASE_B = PI;
const float FASE_C = 0.0f;
const float FASE_D = PI;

// --- PARÁMETROS DE MOVIMIENTO AJUSTADOS (RANGO MÁXIMO) ---
const float Z_NEUTRO       = -10.0f;//30
const float PASO_ALTURA    = 15.0f;//35
float AMP_CADERA_DEG       = 25.0f;//45

// Variables de Control
int   marcha_actual = 2;
float vel_angular   = 0.200f;
const float INVERTIR_MARCHA = -1.0f;
float cmd_vy        = 0.0f;
float tiempo_marcha = 0.0f;

// --- NUEVA VARIABLE HOME ---
bool modo_home = true; // Empieza en posición home por seguridad

// Test patas
int pata_test = 0;
unsigned long pata_test_inicio = 0;
const unsigned long DURACION_TEST_MS = 3000;

BLECharacteristic *pTxCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;

// ============================================================
// Funciones de Soporte
// ============================================================

int gradosAMicrosegundos(float angulo) {
  return 600 + (int)(angulo * (2400.0f - 600.0f) / 180.0f);
}

void resolverRodillaIK(float z_obj, float &q2) {
  float L1 = 30.0f; float L2 = 53.8f;
  z_obj = constrain(z_obj, -(L1 + L2) + 2.0f, -2.0f);
  q2 = asinf(z_obj / L2);
}

void actualizarMarcha() {
  switch (marcha_actual) {
    case 1: vel_angular = 0.12f; break;
    case 2: vel_angular = 0.18f; break;
    case 3: vel_angular = 0.24f; break;
    case 4: vel_angular = 0.30f; break;
    case 5: vel_angular = 0.36f; break;
  }
}

inline void escribirCanal(int canal, float deg, int trim) {
  float deg_final = constrain(deg + trim, 5.0f, 175.0f);
  int us = gradosAMicrosegundos(deg_final);
  pwm.writeMicroseconds(canal, us);
}

void calcularPata(float fase_pata, int dir_c, int dir_r, float &deg_c, float &deg_r, float vy_efectiva) {
  float osc_c = 0.0f;
  float z_t   = Z_NEUTRO;

  if (fabsf(vy_efectiva) > 0.05f) {
    float fase = tiempo_marcha + fase_pata;
    if (fase >= 2.0f * PI) fase -= 2.0f * PI;
    osc_c = -cosf(fase) * AMP_CADERA_DEG * vy_efectiva;
    if (sinf(fase) > 0.0f) z_t += (sinf(fase) * PASO_ALTURA);
  }

  deg_c = 90.0f + (osc_c * dir_c);
  float q2_ik;
  resolverRodillaIK(z_t, q2_ik);
  deg_r = 90.0f + (q2_ik * RAD_TO_DEG * dir_r);
}

void actualizarPata(int idx_pata, float fase, int dir_c, int dir_r, int canal_c, int canal_r, int trim_c, int trim_r) {
  float dc, dr;

  // --- LÓGICA DE HOME ---
  if (modo_home && pata_test == 0) {
    dc = 90.0f;
    dr = 90.0f;
  } else {
    float vy = cmd_vy;
    if (pata_test != 0) {
      vy = (idx_pata == pata_test) ? (1.0f * INVERTIR_MARCHA) : 0.0f;
    }
    calcularPata(fase, dir_c, dir_r, dc, dr, vy);
  }

  escribirCanal(canal_c, dc, trim_c);
  escribirCanal(canal_r, dr, trim_r);
}

// ============================================================
// Lógica BLE y Comandos
// ============================================================

void procesarComando(char cmd) {
  switch (cmd) {
    case 'w': cmd_vy =  1.0f * INVERTIR_MARCHA; pata_test = 0; modo_home = false; break;
    case 's': cmd_vy = -1.0f * INVERTIR_MARCHA; pata_test = 0; modo_home = false; break;
    case 'q': cmd_vy = 0.0f; pata_test = 0; modo_home = true; break; // Stop ahora es Home
    case 'h': cmd_vy = 0.0f; pata_test = 0; modo_home = true; break; // Comando H explícito
    case 'm': if (marcha_actual < 5) { marcha_actual++; actualizarMarcha(); } break;
    case 'n': if (marcha_actual > 1) { marcha_actual--; actualizarMarcha(); } break;
    case 'x': pata_test = 1; pata_test_inicio = millis(); cmd_vy = 0; modo_home = false; break;
    case 'c': pata_test = 2; pata_test_inicio = millis(); cmd_vy = 0; modo_home = false; break;
    case 'v': pata_test = 3; pata_test_inicio = millis(); cmd_vy = 0; modo_home = false; break;
    case 'b': pata_test = 4; pata_test_inicio = millis(); cmd_vy = 0; modo_home = false; break;
  }
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) { deviceConnected = true; }
  void onDisconnect(BLEServer* pServer) { deviceConnected = false; }
};

class RxCharacteristicCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) {
    auto rxValue = pCharacteristic->getValue();
    for (int i = 0; i < rxValue.length(); i++) {
      procesarComando(rxValue[i]);
    }
  }
};

// ============================================================
// Setup & Loop
// ============================================================

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);//27000000)
  pwm.setPWMFreq(PCA_FREQ_HZ);
  delay(100);

  BLEDevice::init("robot_v01_HOME");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  BLECharacteristic *pRxCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxCharacteristic->setCallbacks(new RxCharacteristicCallbacks());
  pService->start();
  pServer->getAdvertising()->start();

  actualizarMarcha();
  delay(600);
}

void loop() {
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    BLEDevice::startAdvertising();
    oldDeviceConnected = false;
  }
  if (deviceConnected && !oldDeviceConnected) oldDeviceConnected = true;

  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate < 20) return;
  lastUpdate = millis();

  // Reset de test
  if (pata_test != 0 && (millis() - pata_test_inicio) > DURACION_TEST_MS) {
    pata_test = 0;
    modo_home = true;
  }

  // Animación de marcha
  if (!modo_home && (fabsf(cmd_vy) > 0.05f || pata_test != 0)) {
    tiempo_marcha += vel_angular;
    if (tiempo_marcha >= 2.0f * PI) tiempo_marcha -= 2.0f * PI;
  } else {
    tiempo_marcha = 0.0f;
  }

  // Actualización física de patas
  actualizarPata(1, FASE_A, DIR_CA, DIR_RA, CH_CA, CH_RA, TRIM_CA, TRIM_RA);
  actualizarPata(2, FASE_B, DIR_CB, DIR_RB, CH_CB, CH_RB, TRIM_CB, TRIM_RB);
  actualizarPata(3, FASE_C, DIR_CC, DIR_RC, CH_CC, CH_RC, TRIM_CC, TRIM_RC);
  actualizarPata(4, FASE_D, DIR_CD, DIR_RD, CH_CD, CH_RD, TRIM_CD, TRIM_RD);
}