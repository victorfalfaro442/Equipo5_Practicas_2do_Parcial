#include <Arduino.h>
#include <math.h>

// ==========================================
// DEFINICIÓN DE PINES Y HARDWARE (ESP32 + L298N + ACS712)
// ==========================================
#define CORRIENTE_PIN 34
#define MOTOR_IN1 25
#define MOTOR_IN2 26
#define MOTOR_PWM 27

const int pwmChannel = 0;
const int freqPWM = 20000;     // 20 kHz
const int resolutionPWM = 8;   // 0 - 255

// ==========================================
// PARÁMETROS FÍSICOS DEL PÉNDULO Y MOTOR
// ==========================================
const float MASA_PENDULO_KG = 0.019f;     // 19 g
const float LONGITUD_BRAZO_M = 0.30f;     // 30 cm
const float GRAVEDAD_MPS2 = 9.81f;
const float TORQUE_PENDULO_NM = MASA_PENDULO_KG * GRAVEDAD_MPS2 * LONGITUD_BRAZO_M; // ~0.05592 N*m

const float KT_INICIAL = 0.22f;
float Kt_motor = KT_INICIAL;

// ==========================================
// CALIBRACIÓN Y FILTRADO DEL ACS712-05B
// ==========================================
const float SENSIBILIDAD_ACS_V_A = 0.185f; // 185 mV/A (ACS712-05B)
const float VREF_ADC = 3.3f;
const float ADC_MAX = 4095.0f;

float offsetVoltajeReposo = 1.65f;
float corrienteFiltradaA = 0.0f;
float torqueEstimadoNm = 0.0f;

// ==========================================
// CONTROLADOR PI DE CORRIENTE / TORQUE
// ==========================================
bool controlActivo = false;
float torqueObjetivoNm = 0.0f;
float corrienteObjetivoA = 0.0f;

float Kp_i = 95.0f;
float Ki_i = 140.0f;
float integralErrorI = 0.0f;
const float INTEGRAL_MAX = 1.5f;

int pwmMinimoEfectivo = 155;
int pwmActualAplicado = 0;

// Temporizadores
unsigned long tUltimoControlMs = 0;
unsigned long tUltimaTelemetriaMs = 0;
const unsigned long PERIODO_CONTROL_MS = 10;     // 100 Hz lazo PI
const unsigned long PERIODO_TELEMETRIA_MS = 50;  // 20 Hz Teleplot

// ==========================================
// SALIDA DE POTENCIA AL PUENTE H (L298N)
// ==========================================
void aplicarPWM(int pwmConSigno) {
  int pwmAbs = constrain(abs(pwmConSigno), 0, 255);

  if (pwmConSigno > 0) {
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
    pwmActualAplicado = pwmAbs;
  } else if (pwmConSigno < 0) {
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, HIGH);
    pwmActualAplicado = -pwmAbs;
  } else {
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, LOW);
    pwmActualAplicado = 0;
  }

  ledcWrite(pwmChannel, pwmAbs);
}

void paradaEmergenciaStop() {
  controlActivo = false;
  torqueObjetivoNm = 0.0f;
  corrienteObjetivoA = 0.0f;
  integralErrorI = 0.0f;
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  ledcWrite(pwmChannel, 0);
  pwmActualAplicado = 0;
}

// ==========================================
// LECTURA, CALIBRACIÓN DE OFFSET Y FILTRADO
// ==========================================
float leerVoltajePromedioADC(int numMuestras, int delayUs) {
  long acum = 0;
  for (int i = 0; i < numMuestras; i++) {
    acum += analogRead(CORRIENTE_PIN);
    delayMicroseconds(delayUs);
  }
  float promedioADC = (float)acum / (float)numMuestras;
  return (promedioADC / ADC_MAX) * VREF_ADC;
}

void calibrarOffsetACS712() {
  paradaEmergenciaStop();
  delay(350);
  offsetVoltajeReposo = leerVoltajePromedioADC(500, 300);
  corrienteFiltradaA = 0.0f;
  torqueEstimadoNm = 0.0f;
}

void reiniciarTodoDesdeCero() {
  paradaEmergenciaStop();
  Kt_motor = KT_INICIAL;
  calibrarOffsetACS712();
  tUltimoControlMs = millis();
  tUltimaTelemetriaMs = millis();
}

void actualizarMedicionCorrienteYTorque() {
  float voltajeMedido = leerVoltajePromedioADC(16, 80);
  float corrienteCrudaA = (voltajeMedido - offsetVoltajeReposo) / SENSIBILIDAD_ACS_V_A;

  // Banda muerta mínima solo para ruido eléctrico puro
  if (fabs(corrienteCrudaA) < 0.008f) {
    corrienteCrudaA = 0.0f;
  }

  const float alpha = 0.25f;
  corrienteFiltradaA = (alpha * corrienteCrudaA) + ((1.0f - alpha) * corrienteFiltradaA);
  torqueEstimadoNm = Kt_motor * corrienteFiltradaA;
}

// ==========================================
// CALIBRACIÓN EXPERIMENTAL DE Kt CON PÉNDULO
// ==========================================
void calibrarKtConPenduloHorizontal() {
  float ktBase = (Kt_motor > 0.01f) ? Kt_motor : KT_INICIAL;
  torqueObjetivoNm = TORQUE_PENDULO_NM;
  corrienteObjetivoA = torqueObjetivoNm / ktBase;
  integralErrorI = 0.0f;
  controlActivo = true;

  unsigned long tInicio = millis();
  unsigned long tPasoAnterior = tInicio;
  float sumaCorriente = 0.0f;
  int conteo = 0;

  while (millis() - tInicio < 2500) {
    unsigned long ahora = millis();
    if (ahora - tPasoAnterior >= PERIODO_CONTROL_MS) {
      float dt = (ahora - tPasoAnterior) / 1000.0f;
      tPasoAnterior = ahora;

      actualizarMedicionCorrienteYTorque();
      float errI = corrienteObjetivoA - fabs(corrienteFiltradaA);
      integralErrorI = constrain(integralErrorI + errI * dt, -INTEGRAL_MAX, INTEGRAL_MAX);

      int pwmCmd = (int)round(Kp_i * errI + Ki_i * integralErrorI);
      if (pwmCmd < pwmMinimoEfectivo) {
        pwmCmd = pwmMinimoEfectivo;
      }
      pwmCmd = constrain(pwmCmd, 0, 255);
      aplicarPWM(pwmCmd);

      // Enviar telemetría durante la calibración para ver en Teleplot
      if (ahora - tUltimaTelemetriaMs >= PERIODO_TELEMETRIA_MS) {
        tUltimaTelemetriaMs = ahora;
        Serial.print(">Corriente_Medida_A:");
        Serial.println(corrienteFiltradaA, 4);
        Serial.print(">Torque_Estimado_Nm:");
        Serial.println(torqueEstimadoNm, 5);
        Serial.print(">Torque_Objetivo_Nm:");
        Serial.println(torqueObjetivoNm, 5);
        Serial.print(">PWM_Aplicado:");
        Serial.println(pwmActualAplicado);
        Serial.print(">Kt_Calculado:");
        Serial.println(Kt_motor, 4);
      }

      if (millis() - tInicio > 700) {
        sumaCorriente += fabs(corrienteFiltradaA);
        conteo++;
      }
    }
    yield();
  }

  float corrientePromedioSosten = (conteo > 0) ? (sumaCorriente / (float)conteo) : 0.0f;
  if (corrientePromedioSosten >= 0.008f) {
    float ktCalculado = TORQUE_PENDULO_NM / corrientePromedioSosten;
    // Limitar a un rango físico razonable para evitar picos por ruido extremo
    if (ktCalculado >= 0.005f && ktCalculado <= 5.0f) {
      Kt_motor = ktCalculado;
    }
  }

  tUltimoControlMs = millis();
  paradaEmergenciaStop();
}

// ==========================================
// LAZO DE CONTROL PI DE CORRIENTE / TORQUE
// ==========================================
void ejecutarControlPI(float dt) {
  if (!controlActivo) {
    aplicarPWM(0);
    corrienteObjetivoA = 0.0f;
    return;
  }

  float ktSeguro = (Kt_motor > 0.005f) ? Kt_motor : KT_INICIAL;
  corrienteObjetivoA = torqueObjetivoNm / ktSeguro;

  float signoTorque = (torqueObjetivoNm >= 0.0f) ? 1.0f : -1.0f;
  float corrienteAbsObj = fabs(corrienteObjetivoA);
  float corrienteAbsMed = fabs(corrienteFiltradaA);

  float errorCorriente = corrienteAbsObj - corrienteAbsMed;

  integralErrorI += errorCorriente * dt;
  integralErrorI = constrain(integralErrorI, -INTEGRAL_MAX, INTEGRAL_MAX);

  float salidaPI = (Kp_i * errorCorriente) + (Ki_i * integralErrorI);

  int pwmSalida = 0;
  if (corrienteAbsObj > 0.002f) {
    pwmSalida = (int)round(salidaPI);
    if (pwmSalida > 0 && pwmSalida < pwmMinimoEfectivo) {
      pwmSalida = pwmMinimoEfectivo;
    }
    pwmSalida = constrain(pwmSalida, 0, 255) * (int)signoTorque;
  } else {
    pwmSalida = 0;
    integralErrorI = 0.0f;
  }

  aplicarPWM(pwmSalida);
}

// ==========================================
// TELEMETRÍA PURA PARA TELEPLOT
// ==========================================
void enviarTelemetriaTeleplot() {
  unsigned long ahora = millis();
  if (ahora - tUltimaTelemetriaMs >= PERIODO_TELEMETRIA_MS) {
    tUltimaTelemetriaMs = ahora;

    float torqueObjVisible = controlActivo ? torqueObjetivoNm : 0.0f;

    Serial.print(">Corriente_Medida_A:");
    Serial.println(corrienteFiltradaA, 4);

    Serial.print(">Torque_Estimado_Nm:");
    Serial.println(torqueEstimadoNm, 5);

    Serial.print(">Torque_Objetivo_Nm:");
    Serial.println(torqueObjVisible, 5);

    Serial.print(">PWM_Aplicado:");
    Serial.println(pwmActualAplicado);

    Serial.print(">Kt_Calculado:");
    Serial.println(Kt_motor, 4);
  }
}

// ==========================================
// PROCESADOR DE ÓRDENES DESDE TELEPLOT
// ==========================================
void procesarComandosTeleplot() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "STOP") {
      paradaEmergenciaStop();
    } else if (cmd == "RESET_ALL") {
      reiniciarTodoDesdeCero();
    } else if (cmd == "OFF") {
      calibrarOffsetACS712();
    } else if (cmd == "CAL_KT") {
      calibrarKtConPenduloHorizontal();
    } else if (cmd.startsWith("T:")) {
      torqueObjetivoNm = cmd.substring(2).toFloat();
      integralErrorI = 0.0f;
      controlActivo = true;
    } else if (cmd.startsWith("I:")) {
      corrienteObjetivoA = cmd.substring(2).toFloat();
      torqueObjetivoNm = corrienteObjetivoA * Kt_motor;
      integralErrorI = 0.0f;
      controlActivo = true;
    } else if (cmd.startsWith("KT:")) {
      float ktNuevo = cmd.substring(3).toFloat();
      if (ktNuevo > 0.0001f) {
        Kt_motor = ktNuevo;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(CORRIENTE_PIN, INPUT);
  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_PWM, OUTPUT);

  ledcSetup(pwmChannel, freqPWM, resolutionPWM);
  ledcAttachPin(MOTOR_PWM, pwmChannel);

  calibrarOffsetACS712();
  tUltimoControlMs = millis();
  tUltimaTelemetriaMs = millis();
}

void loop() {
  procesarComandosTeleplot();

  unsigned long ahora = millis();
  if (ahora - tUltimoControlMs >= PERIODO_CONTROL_MS) {
    float dt = (ahora - tUltimoControlMs) / 1000.0f;
    tUltimoControlMs = ahora;

    actualizarMedicionCorrienteYTorque();
    ejecutarControlPI(dt);
  }

  enviarTelemetriaTeleplot();
}