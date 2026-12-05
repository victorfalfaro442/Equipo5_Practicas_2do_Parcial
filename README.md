# Proyecto del 3er Parcial — Estimación y Control de Torque de un Motor DC por Corriente

Este proyecto implementa la estimación del torque electromagnético (tau = Kt * I) a partir de la corriente medida con un sensor **ACS712-05B** y un lazo de control **PI** en un **ESP32** acoplado a un puente H **L298N**, operado y visualizado en tiempo real mediante **Teleplot** en VS Code.

---

## 1. Conexiones del Sistema

> **Nota de seguridad eléctrica:** Conecta siempre la tierra (**GND**) en común entre el ESP32, la fuente de alimentación del motor (12 V), el módulo L298N y el sensor ACS712. En el módulo L298N de Steren, asegúrate de que `CSA` y `CSB` estén puenteados a `GND` y que el jumper de `ENA` esté retirado para aplicar PWM desde el ESP32.

### Tabla de conexiones

| Componente | Pin / Borne del Componente | Pin del ESP32 / Conexión | Observaciones |
| :--- | :--- | :--- | :--- |
| **Sensor ACS712-05B** | `VCC` | `5V` (fuente regulada / LM7805) | Alimentación nominal del sensor (185 mV/A) |
| **Sensor ACS712-05B** | `GND` | `GND` común | Referencia compartida con ESP32 y L298N |
| **Sensor ACS712-05B** | `OUT` | `GPIO 34` (ADC1) | Lectura analógica (revisar divisor si supera 3.3 V) |
| **Puente H L298N** | `IN1` | `GPIO 25` | Sentido de giro 1 |
| **Puente H L298N** | `IN2` | `GPIO 26` | Sentido de giro 2 |
| **Puente H L298N** | `ENA` | `GPIO 27` | Señal PWM (20 kHz, 8 bits: 0 a 255) |
| **Puente H L298N** | `12V` / `VMS` | Fuente `12V DC` (+) | Alimentación de potencia del motor |
| **Puente H L298N** | `GND` | Fuente `12V DC` (-) y `GND` ESP32 | Tierra común obligatoria |
| **Puente H L298N** | `OUT1` / `OUT2` | Terminales del Motor DC | Conexión de armadura del motor |

---

## 2. Cálculo de la Constante de Torque (Kt)

### Fundamento teórico
En un motor de corriente directa, el torque electromagnético desarrollado es directamente proporcional a la corriente de armadura:

`tau = Kt * I`

donde:
* `tau`: torque en N*m.
* `Kt`: constante de torque en N*m/A.
* `I`: corriente en amperes (A).

### Datos experimentales del péndulo
Para caracterizar el sistema se empleó un brazo de radio `r = 30 cm = 0.30 m` con una masa colgante en el extremo de `m = 19 g = 0.019 kg`, tomando `g = 9.81 m/s^2`.

El torque de referencia en posición horizontal es:

`tau_pendulo = m * g * r = 0.019 kg * 9.81 m/s^2 * 0.30 m ≈ 0.05592 N*m`

*(Reemplaza los valores entre corchetes con los datos exactos registrados en tu prueba)*:
* **Offset en reposo medido (`OFF` / `RESET_ALL`):** `[0.025] A`
* **Torque de carga aplicado:** `0.05592 N*m`
* **Corriente promedio medida en sostén (`I_sosten`):** `[0.7751] A`
* **Constante de torque calculada:**

`Kt = tau_pendulo / I_sosten = 0.05592 N*m / [0.0215] A = [0.7214] N*m/A`

*(En el firmware se utiliza un valor inicial por defecto de `0.22 N*m/A`, actualizable en vivo mediante `CAL_KT` o `KT:<valor>`).*

---

## 3. Explicación del Control y Telemetría

### Medición y estimación
1. **Calibración de offset y filtrado:** Al iniciar (o con `RESET_ALL` / `OFF`), el ESP32 promedia lecturas del `GPIO 34` con el motor detenido para obtener el voltaje de reposo (`offsetVoltajeReposo`). Durante la operación, convierte a amperes restando el offset, dividiendo entre `0.185 V/A` y aplicando un filtro exponencial (EMA) para reducir el ruido del PWM de 20 kHz.
2. **Estimación de torque:** A partir de la corriente filtrada se calcula en tiempo real:

`torque_estimado = Kt * I_filtrada`

### Lazo de control PI de corriente / torque
1. **Conversión de referencia:** Cuando el usuario envía un torque objetivo `T:<valor>`, el ESP32 calcula la corriente objetivo:

`I_objetivo = torque_objetivo / Kt`

2. **Acción PI con anti-windup:** Cada `10 ms` (`100 Hz`) se calcula el error de corriente `error_I = |I_objetivo| - |I_filtrada|` y se ajusta el ciclo de trabajo PWM:

`salida_PI = (Kp_i * error_I) + (Ki_i * integral_error_I)`

con saturación anti-windup en el integrador, compensación de zona muerta mínima (`pwmMinimoEfectivo`) y límite de salida de `0` a `255` hacia el L298N.
3. **Prueba de perturbación / frenado:** Al frenar el eje con la mano o aplicar carga externa mientras el control está activo, la demanda de corriente y la oposición mecánica cambian, y el lazo PI ajusta el `PWM_Aplicado` para sostener el torque objetivo.

### Variables graficadas en Teleplot (`115200` baudios)
* `>Corriente_Medida_A:`
* `>Torque_Estimado_Nm:`
* `>Torque_Objetivo_Nm:`
* `>PWM_Aplicado:`
* `>Kt_Calculado:`

### Comandos desde Teleplot
* `RESET_ALL` — Detiene el motor, restablece el estado inicial y recalibra el offset del sensor en reposo.
* `OFF` — Recalibra el offset en reposo del ACS712.
* `CAL_KT` — Estima `Kt` aplicando el torque del péndulo (`0.05592 N*m`) y midiendo la corriente promedio.
* `KT:<valor>` — Fija manualmente `Kt` en `N*m/A` (ej. `KT:0.22`).
* `T:<valor>` — Activa el lazo PI para el torque objetivo en `N*m` (ej. `T:0.0559`).
* `I:<valor>` — Activa el lazo PI para una corriente objetivo en amperes (ej. `I:0.25`).
* `STOP` — Parada de emergencia inmediata (corta `IN1`, `IN2`, `PWM` y desactiva el control).
