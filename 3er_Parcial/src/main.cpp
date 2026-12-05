#include <Arduino.h>
#include <math.h>

// ==========================================
// DEFINICIÓN DE PINES Y HARDWARE
// ==========================================
#define ENCODER_A 18
#define ENCODER_B 19
#define SENSOR_FC51_PIN 33
#define CORRIENTE_PIN 34  // ACS712

#define MOTOR_IN1 25
#define MOTOR_IN2 26
#define MOTOR_PWM 27

const int pwmChannel = 0;
const int freqPWM = 20000;    // 20 kHz
const int resolutionPWM = 8;  // 8 bits (0 - 255)

// ==========================================
// MÁQUINA DE ESTADOS Y VARIABLES GLOBALES
// ==========================================
enum EstadosSistema {
  CALIBRANDO,
  MENU_ESPERA,
  CONTROL_POSICION,
  CONTROL_VELOCIDAD,
  EJECUTANDO_TEST
};
EstadosSistema estadoActual = CALIBRANDO;

// Encoder y Posición
volatile long posicionPulsos = 0;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
float CPR_CALIBRADO = 360.0; 
bool sistemaCalibrado = false;

// Variables de Velocidad Real
float rpmActual = 0.0;
unsigned long tUltimaMedicionRPM = 0;
long ultimosPulsosRPM = 0;

// Ganancias PID Posición y Velocidad
float Kp_p = 2.9;
float Ki_p = 0.0;
float Kd_p = 0.3;
float errorP_acum = 0.0;

float Kp_v = 1.4;
float Ki_v = 0.25;
float Kd_v = 0.05;

// Errores PID
float errorP_anterior = 0.0;
float errorV_anterior = 0.0;
float errorV_acum = 0.0;

// Trayectorias de Posición
float gradosObjetivo = 0.0;
float gradosIniciales = 0.0;
unsigned long tiempoInicioTrayectoria = 0;
float duracionTrayectoriaPos_s = 2.0;
float deltaTrayectoriaCorto = 0.0;

// Perfiles de Prueba (Curvas 1 a 9)
int tipoPerfilSeleccionado = 1; 
unsigned long tiempoInicioTest = 0;
float objetivoRPMVelocidad = 0.0;
unsigned long tiempoInicioVelocidad = 0;
float duracionVelocidad_s = 0.0;

// Temporizador para Telemetría Universal (Cada 100ms)
unsigned long tUltimaImpresionSerial = 0;

// Sensor de Corriente ACS712
float offsetVoltajeCeroACS = 2.5; 
const float sensibilidadACS = 0.185; 

// ==========================================
// MODELO MATEMÁTICO DEL MOTOR DC (PARALELO)
// ==========================================
const float Ra = 3.2;          
const float La = 0.01;         
const float Kt = 0.05;         
const float Ke = 0.05;         
const float J_inercia = 0.0001;
const float b_friccion = 0.00002;

float omega_modelo = 0.0;       
float corriente_modelo = 0.0;   
float posicion_modelo_deg = 0.0;
unsigned long t_ultimo_modelo_us = 0;

// ==========================================
// INTERRUPCIÓN DEL ENCODER
// ==========================================
void IRAM_ATTR ISR_EncoderA() {
  int b = digitalRead(ENCODER_B);
  portENTER_CRITICAL_ISR(&timerMux);
  if (b > 0) {
    posicionPulsos++; 
  } else {
    posicionPulsos--; 
  }
  portEXIT_CRITICAL_ISR(&timerMux);
}

// ==========================================
// CONTROL DEL PUENTE H (L298N)
// ==========================================
void aplicarMotor(int pwm) {
  int pwmVal = constrain(abs(pwm), 0, 255);
  if (pwm > 0) {
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
  } else if (pwm < 0) {
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, HIGH);
  } else {
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, LOW);
    pwmVal = 0;
  }
  ledcWrite(pwmChannel, pwmVal);
}

// ==========================================
// MÓDULO DE CORRIENTE (ACS712)
// ==========================================
void calibrarCeroCorriente() {
  float suma = 0;
  int muestras = 200;
  for (int i = 0; i < muestras; i++) {
    suma += analogRead(CORRIENTE_PIN);
    delayMicroseconds(500);
  }
  float promedioADC = suma / (float)muestras;
  offsetVoltajeCeroACS = (promedioADC / 4095.0) * 3.3; 
}

float obtenerCorrienteActual() {
  long sumaLecturas = 0;
  int muestras = 10;
  for (int i = 0; i < muestras; i++) {
    sumaLecturas += analogRead(CORRIENTE_PIN);
    delayMicroseconds(100);
  }
  float promedioADC = (float)sumaLecturas / (float)muestras;
  float voltajeSensor = (promedioADC / 4095.0) * 3.3;

  float corrienteAmps = (voltajeSensor - offsetVoltajeCeroACS) / sensibilidadACS;
  if (abs(corrienteAmps) < 0.03) {
    corrienteAmps = 0.0;
  }
  return corrienteAmps;
}

// ==========================================
// TELEMETRÍA UNIVERSAL (COMPARACIÓN DIRECTA)
// ==========================================
void enviarTelemetriaUniversal(float rpmObj, float gradosObj, float errorPos, float pwmVal) {
  unsigned long tNow = millis();
  if (tNow - tUltimaImpresionSerial >= 100) { 
    tUltimaImpresionSerial = tNow;
    
    if (isnan(posicion_modelo_deg) || isinf(posicion_modelo_deg)) posicion_modelo_deg = 0.0;
    if (isnan(omega_modelo) || isinf(omega_modelo)) omega_modelo = 0.0;

    long posActualPulsos = 0;
    portENTER_CRITICAL(&timerMux);
    posActualPulsos = posicionPulsos;
    portEXIT_CRITICAL(&timerMux);
    
    // Grados acumulados reales (físico) y modelo para comparación directa de movimiento
    float gradosActualesCrudos = ((float)posActualPulsos / CPR_CALIBRADO) * 360.0;
    float rpmModeloVal = (omega_modelo * 180.0 / M_PI) / 6.0; // Conversión de rad/s a RPM

    // --- GRÁFICAS DE COMPARACIÓN PRINCIPALES ---
    Serial.print(">Grados_Actuales:"); Serial.println(gradosActualesCrudos);
    Serial.print(">Posicion_Modelo_Deg:"); Serial.println(posicion_modelo_deg);
    Serial.print(">RPM_Real:"); Serial.println(rpmActual);
    Serial.print(">RPM_Modelo:"); Serial.println(rpmModeloVal);

    // --- VARIABLES DE SETPOINT Y CONTROL ---
    Serial.print(">Grados_Objetivo:"); Serial.println(gradosObj);
    Serial.print(">RPM_Objetivo:"); Serial.println(rpmObj);
    Serial.print(">Error_Posicion:"); Serial.println(errorPos);
    Serial.print(">Corriente_Real_A:"); Serial.println(obtenerCorrienteActual());
    Serial.print(">Corriente_Modelo_A:"); Serial.println(corriente_modelo);
    Serial.print(">PWM_Aplicado:"); Serial.println(pwmVal);
  }
}

// ==========================================
// SIMULACIÓN DEL MODELO CON PROTECCIÓN
// ==========================================
void actualizarModeloMatematico(float pwmAplicado) {
  unsigned long t_actual = micros();
  long dt_us = (long)(t_actual - t_ultimo_modelo_us);
  
  if (dt_us <= 0 || dt_us > 50000) {
    dt_us = 15000; 
  }
  t_ultimo_modelo_us = t_actual;
  float dt = dt_us / 1000000.0;

  if (isnan(omega_modelo)) omega_modelo = 0.0;
  if (isnan(corriente_modelo)) corriente_modelo = 0.0;
  if (isnan(posicion_modelo_deg)) posicion_modelo_deg = 0.0;

  float voltajeAplicado = (pwmAplicado / 255.0) * 12.0; 

  float d_corriente = (voltajeAplicado - (Ra * corriente_modelo) - (Ke * omega_modelo)) / La;
  corriente_modelo += d_corriente * dt;

  float d_omega = ((Kt * corriente_modelo) - (b_friccion * omega_modelo)) / J_inercia;
  omega_modelo += d_omega * dt;

  posicion_modelo_deg += (omega_modelo * (180.0 / M_PI)) * dt;
}

// ==========================================
// CÁLCULO DE RPM REAL
// ==========================================
void actualizarRPM() {
  unsigned long t_actual = millis();
  if (t_actual - tUltimaMedicionRPM >= 25) { 
    long pulsosActuales = 0;
    portENTER_CRITICAL(&timerMux);
    pulsosActuales = posicionPulsos;
    portEXIT_CRITICAL(&timerMux);

    long deltaPulsos = pulsosActuales - ultimosPulsosRPM;
    float dt_min = (t_actual - tUltimaMedicionRPM) / 60000.0;
    
    if (dt_min > 0) {
      rpmActual = ((float)deltaPulsos / CPR_CALIBRADO) / dt_min;
    }
    
    ultimosPulsosRPM = pulsosActuales;
    tUltimaMedicionRPM = t_actual;
  }
}

// ==========================================
// CALIBRACIÓN INICIAL ROBUSTA (PWM = 125)
// ==========================================
void ejecutarCalibracionInicial() {
  aplicarMotor(0);
  delay(500);

  Serial.println("[CALIBRACIÓN] Buscando cero absoluto con sensor FC-51...");

  int pwmBusqueda = 155; 
  unsigned long tTimeoutSens = millis();
  
  while (digitalRead(SENSOR_FC51_PIN) == LOW) {
    aplicarMotor(-pwmBusqueda);
    delay(15);
    if (millis() - tTimeoutSens > 4000) break;
    yield();
  }
  aplicarMotor(0);
  delay(200);

  unsigned long tBusq = millis();
  while (digitalRead(SENSOR_FC51_PIN) == HIGH) {
    aplicarMotor(pwmBusqueda);
    delay(5);
    if (millis() - tBusq > 8000) break;
    yield();
  }
  aplicarMotor(0);
  delay(200);

  portENTER_CRITICAL(&timerMux);
  posicionPulsos = 0;
  portEXIT_CRITICAL(&timerMux);

  long pulsosInicioVuelta = 0;
  portENTER_CRITICAL(&timerMux);
  pulsosInicioVuelta = posicionPulsos;
  portEXIT_CRITICAL(&timerMux);

  unsigned long tCpr1 = millis();
  while (digitalRead(SENSOR_FC51_PIN) == LOW) { 
    aplicarMotor(pwmBusqueda);
    delay(2);
    if (millis() - tCpr1 > 4000) break;
    yield();
  }
  
  unsigned long tCpr2 = millis();
  while (digitalRead(SENSOR_FC51_PIN) == HIGH) { 
    aplicarMotor(pwmBusqueda);
    delay(2);
    if (millis() - tCpr2 > 6000) break;
    yield();
  }

  long pulsosFinVuelta = 0;
  portENTER_CRITICAL(&timerMux);
  pulsosFinVuelta = posicionPulsos;
  portEXIT_CRITICAL(&timerMux);

  aplicarMotor(0); 
  delay(300);

  long pulsosCalculados = abs(pulsosFinVuelta - pulsosInicioVuelta);
  if (pulsosCalculados > 100 && pulsosCalculados < 15000) {
    CPR_CALIBRADO = (float)pulsosCalculados; 
  } else {
    CPR_CALIBRADO = 360.0; 
  }

  unsigned long tHoldStart = 0;
  bool holding = false;
  int direccionCorreccion = 1; 
  unsigned long tTimeoutCaza = millis();

  while (true) {
    int sensorVal = digitalRead(SENSOR_FC51_PIN);

    if (sensorVal == LOW) { 
      aplicarMotor(0); 
      if (!holding) {
        holding = true;
        tHoldStart = millis();
      } else {
        if (millis() - tHoldStart >= 3000) {
          break; 
        }
      }
    } else { 
      if (holding) {
        holding = false; 
        direccionCorreccion *= -1; 
      }
      aplicarMotor(100 * direccionCorreccion); 
    }
    
    if (millis() - tTimeoutCaza > 15000) {
      break;
    }
    yield();
    delay(10);
  }

  aplicarMotor(0);
  delay(300);

  portENTER_CRITICAL(&timerMux);
  posicionPulsos = 0; 
  posicion_modelo_deg = 0.0; 
  portEXIT_CRITICAL(&timerMux);

  sistemaCalibrado = true;
  estadoActual = MENU_ESPERA;
  Serial.println("==================================================");
  Serial.print("[CALIBRACIÓN EXITOSA] CPR Medido: "); Serial.println(CPR_CALIBRADO);
  Serial.println("Sistema listo. Comandos: CAL, R, C:1-9, P:grados,tiempo, V:rpm,tiempo");
  Serial.println("==================================================");
}

// ==========================================
// LAZO DE CONTROL DE POSICIÓN
// ==========================================
void loopControlPosicion() {
  actualizarRPM();
  unsigned long tiempoActual = millis();
  float tTranscurrido = (tiempoActual - tiempoInicioTrayectoria) / 1000.0;

  float s = tTranscurrido / duracionTrayectoriaPos_s;
  if (s > 1.0) s = 1.0;

  float factorPos = (10.0 * s * s * s) - (15.0 * s * s * s * s) + (6.0 * s * s * s * s * s);
  float gradosDeseadosActuales = gradosIniciales + (deltaTrayectoriaCorto * factorPos);
  
  float s_next = (tTranscurrido + 0.001) / duracionTrayectoriaPos_s;
  if (s_next > 1.0) s_next = 1.0;
  float factorPos_next = (10.0 * s_next * s_next * s_next) - (15.0 * s_next * s_next * s_next * s_next) + (6.0 * s_next * s_next * s_next * s_next * s_next);
  float velocidadFeedforwardDegS = (deltaTrayectoriaCorto * (factorPos_next - factorPos)) / 0.001;
  float rpmFeedforward = velocidadFeedforwardDegS / 6.0;

  long posicionActualPulsos = 0;
  portENTER_CRITICAL(&timerMux);
  posicionActualPulsos = posicionPulsos;
  portEXIT_CRITICAL(&timerMux);
  
  float gradosActualesCrudos = ((float)posicionActualPulsos / CPR_CALIBRADO) * 360.0;

  float errorPosicion = gradosDeseadosActuales - gradosActualesCrudos;

  errorP_acum += errorPosicion;
  errorP_acum = constrain(errorP_acum, -150.0, 150.0);

  float derivadaPosicion = errorPosicion - errorP_anterior;
  errorP_anterior = errorPosicion;

  float velocidadPedida = rpmFeedforward + (Kp_p * errorPosicion) + (Ki_p * errorP_acum) + (Kd_p * derivadaPosicion);
  velocidadPedida = constrain(velocidadPedida, -200.0, 200.0); 

  float errorVelocidad = velocidadPedida - rpmActual;
  errorV_acum += errorVelocidad;
  errorV_acum = constrain(errorV_acum, -250, 250); 
  float derivadaVelocidad = errorVelocidad - errorV_anterior;
  errorV_anterior = errorVelocidad;

  float pwmFeedforward = (velocidadPedida / 200.0) * 255.0; 
  float salidaPWM = pwmFeedforward + (Kp_v * errorVelocidad) + (Ki_v * errorV_acum) + (Kd_v * derivadaVelocidad);

  int pwmFinal = 0;
  float toleranciaLlegada = 0.2; 

  if (abs(gradosObjetivo - gradosActualesCrudos) > toleranciaLlegada || abs(velocidadPedida) > 0.5) {
    int signo = (salidaPWM > 0) ? 1 : -1;
    pwmFinal = (int)abs(salidaPWM);
    
    int pwmMinimo = 60; 
    if (pwmFinal > 0 && pwmFinal < pwmMinimo) {
      pwmFinal = pwmMinimo; 
    }
    
    pwmFinal = constrain(pwmFinal, 0, 255); 
    pwmFinal *= signo;
  } else {
    pwmFinal = 0; 
    errorV_acum = 0; 
    errorP_acum = 0;
  }

  aplicarMotor(pwmFinal);

  actualizarModeloMatematico((float)pwmFinal);
  enviarTelemetriaUniversal(0.0, gradosDeseadosActuales, errorPosicion, (float)pwmFinal);

  delay(15);
}

// ==========================================
// LAZO DE CONTROL DE VELOCIDAD PERMANENTE
// ==========================================
void loopControlVelocidad() {
  actualizarRPM();
  unsigned long tiempoActual = millis();
  float tTranscurrido = (tiempoActual - tiempoInicioVelocidad) / 1000.0;

  float velocidadDeseada = 0.0;
  if (tTranscurrido >= duracionVelocidad_s) {
    velocidadDeseada = objetivoRPMVelocidad; 
  } else {
    float s = tTranscurrido / duracionVelocidad_s;
    float factor = (10.0 * s * s * s) - (15.0 * s * s * s * s) + (6.0 * s * s * s * s * s);
    velocidadDeseada = objetivoRPMVelocidad * factor;
  }

  float errorVelocidad = velocidadDeseada - rpmActual;
  errorV_acum += errorVelocidad;
  errorV_acum = constrain(errorV_acum, -300, 300);
  float derivadaVelocidad = errorVelocidad - errorV_anterior;
  errorV_anterior = errorVelocidad;

  float pwmFeedforward = (velocidadDeseada / 200.0) * 255.0;
  float salidaPWM = pwmFeedforward + (Kp_v * errorVelocidad) + (Ki_v * errorV_acum) + (Kd_v * derivadaVelocidad);

  int pwmFinal = constrain((int)salidaPWM, -255, 255);
  aplicarMotor(pwmFinal);

  actualizarModeloMatematico((float)pwmFinal);
  enviarTelemetriaUniversal(velocidadDeseada, 0.0, 0.0, (float)pwmFinal);

  delay(15);
}

// ==========================================
// EJECUCIÓN DE PERFILES DE PRUEBA (C:1 A C:9)
// ==========================================
void loopEjecucionTest() {
  actualizarRPM();
  float t = (millis() - tiempoInicioTest) / 1000.0;
  float rpmDeseadaTest = 0.0;

  switch (tipoPerfilSeleccionado) {
    case 1: rpmDeseadaTest = 50.0; break;
    case 2: rpmDeseadaTest = 20.0 + (15.0 * t); if (rpmDeseadaTest > 100.0) rpmDeseadaTest = 100.0; break;
    case 3: 
      if (t < 1.0) rpmDeseadaTest = 80.0 * t;
      else if (t <= 3.0) rpmDeseadaTest = 80.0;
      else if (t <= 4.0) rpmDeseadaTest = 80.0 * (4.0 - t);
      else rpmDeseadaTest = 0.0;
      break;
    case 4: rpmDeseadaTest = 50.0 + 30.0 * sin(2.0 * M_PI * 0.5 * t); break;
    case 5: rpmDeseadaTest = (((int)(t / 2.0)) % 2 == 0) ? 30.0 : 80.0; break;
    case 6: rpmDeseadaTest = 10.0 * pow(1.0 + 0.4 * t, 1.2); if (rpmDeseadaTest > 120.0) rpmDeseadaTest = 120.0; break;
    case 7: rpmDeseadaTest = 90.0 * exp(-pow((t - 3.0) / 1.0, 2)); break;
    case 8: rpmDeseadaTest = 80.0 * (fmod(t, 4.0) / 4.0); break;
    case 9: rpmDeseadaTest = 50.0 + ((random(-300, 300) / 10.0)); break;
    default: rpmDeseadaTest = 50.0; break;
  }

  float errorVelocidad = rpmDeseadaTest - rpmActual;
  errorV_acum += errorVelocidad;
  errorV_acum = constrain(errorV_acum, -300, 300);
  float derivadaVelocidad = errorVelocidad - errorV_anterior;
  errorV_anterior = errorVelocidad;

  float pwmFeedforward = (rpmDeseadaTest / 200.0) * 255.0;
  float salidaPWM = pwmFeedforward + (Kp_v * errorVelocidad) + (Ki_v * errorV_acum) + (Kd_v * derivadaVelocidad);

  int pwmFinal = constrain((int)salidaPWM, -255, 255);
  aplicarMotor(pwmFinal);

  actualizarModeloMatematico((float)pwmFinal);
  
  // Se envían las RPM deseadas del test como setpoint real de velocidad para la gráfica
  enviarTelemetriaUniversal(rpmDeseadaTest, 0.0, 0.0, (float)pwmFinal);

  delay(15);
}

// ==========================================
// PROCESADOR DE COMANDOS SERIALES
// ==========================================
void procesarComandosSeriales() {
  if (Serial.available() > 0) {
    String comando = Serial.readStringUntil('\n');
    comando.trim();
    comando.toUpperCase(); 

    if (comando == "CAL") {
      Serial.println("[COMANDO] Reiniciando calibración...");
      estadoActual = CALIBRANDO;
    }
    else if (comando == "R") {
      aplicarMotor(0);
      estadoActual = MENU_ESPERA;
      Serial.println("[COMANDO] Motor detenido.");
    }
    else if (comando.startsWith("C:")) {
      int perfil = comando.substring(2).toInt();
      if (perfil >= 1 && perfil <= 9) {
        tipoPerfilSeleccionado = perfil;
        tiempoInicioTest = millis();
        estadoActual = EJECUTANDO_TEST;
        Serial.print("[COMANDO] Perfil de Prueba N°: "); Serial.println(tipoPerfilSeleccionado);
      }
    }
    else if (comando.startsWith("P:")) {
      int comaIndex = comando.indexOf(',');
      if (comaIndex != -1) {
        float objetivo = comando.substring(2, comaIndex).toFloat();
        float duracion = comando.substring(comaIndex + 1).toFloat();

        if (duracion > 0.0) {
          long posActualPulsos = 0;
          portENTER_CRITICAL(&timerMux);
          posActualPulsos = posicionPulsos;
          portEXIT_CRITICAL(&timerMux);

          gradosIniciales = ((float)posActualPulsos / CPR_CALIBRADO) * 360.0;
          gradosObjetivo = objetivo;
          duracionTrayectoriaPos_s = duracion;
          tiempoInicioTrayectoria = millis();

          deltaTrayectoriaCorto = gradosObjetivo - gradosIniciales;
          while (deltaTrayectoriaCorto > 180.0)  deltaTrayectoriaCorto -= 360.0;
          while (deltaTrayectoriaCorto < -180.0) deltaTrayectoriaCorto += 360.0;

          errorP_anterior = 0.0;
          errorP_acum = 0.0;
          errorV_acum = 0.0;

          estadoActual = CONTROL_POSICION;
        }
      }
    }
    else if (comando.startsWith("V:")) {
      int comaIndex = comando.indexOf(',');
      if (comaIndex != -1) {
        float rpmObj = comando.substring(2, comaIndex).toFloat();
        float duracionV = comando.substring(comaIndex + 1).toFloat();

        objetivoRPMVelocidad = rpmObj;
        duracionVelocidad_s = duracionV;
        tiempoInicioVelocidad = millis();

        errorV_acum = 0.0;
        estadoActual = CONTROL_VELOCIDAD;
      }
    }
  }
}

// ==========================================
// SETUP Y LOOP PRINCIPAL
// ==========================================
void setup() {
  Serial.begin(115200);

  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  pinMode(SENSOR_FC51_PIN, INPUT);
  pinMode(CORRIENTE_PIN, INPUT);

  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_PWM, OUTPUT);

  ledcSetup(pwmChannel, freqPWM, resolutionPWM);
  ledcAttachPin(MOTOR_PWM, pwmChannel);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A), ISR_EncoderA, RISING);

  calibrarCeroCorriente();
  estadoActual = CALIBRANDO;
}

void loop() {
  procesarComandosSeriales();
  actualizarRPM();

  if (estadoActual != CALIBRANDO) {
    enviarTelemetriaUniversal(0.0, 0.0, 0.0, 0.0);
  }

  switch (estadoActual) {
    case CALIBRANDO:
      ejecutarCalibracionInicial();
      break;
      
    case MENU_ESPERA:
      actualizarModeloMatematico(0.0);
      delay(15);
      break;
      
    case CONTROL_POSICION:
      loopControlPosicion();
      break;

    case CONTROL_VELOCIDAD:
      loopControlVelocidad();
      break;

    case EJECUTANDO_TEST:
      loopEjecucionTest();
      break;
  }
}