#include <Wire.h>
#include <WiFi.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =========================================================================
// 1. DEFINICIÓN DE PINES - SWIMCORE REV 1.0 (XIAO ESP32-S3 + MPU-6050)
// =========================================================================
#define PIN_ADC_BAT    D1   // GPIO2 - Divisor 100k/100k (V_ADC = V_BAT / 2)
#define PIN_IMU_INT    D2   // GPIO3 - Interrupción INT del sensor (opcional)
#define PIN_MOTOR_CTRL D3   // GPIO4 - Base transistor NPN MMBT2222A
#define PIN_I2C_SDA    D4   // GPIO5 - Bus I2C compartido (MPU-6050 + OLED)
#define PIN_I2C_SCL    D5   // GPIO6 - Bus I2C compartido (MPU-6050 + OLED)

// =========================================================================
// 2. PARÁMETROS DE ALBERCA Y CALIBRACIÓN DE TOQUE DE PARED
// =========================================================================
const float    DISTANCIA_VUELTA_M      = 25.0f;   // Alberca semiolímpica (25 m)
const float    META_PARCIAL_M          = 250.0f;  // Alerta háptica cada 250 m
const uint32_t TIEMPO_PREPARACION_MS   = 10000;   // 10 s antes de iniciar cronómetro
const uint32_t COOLDOWN_VUELTA_MS      = 12000;   // 12 s mínimos entre vueltas reales
const uint32_t VENTANA_GIRO_MS         = 1400;    // Ventana máx. entre toque y empuje
const uint32_t MUESTREO_IMU_MS         = 10;      // 100 Hz
const uint32_t REFRESCO_OLED_MS        = 100;     // 10 FPS en pantalla

// Umbrales físicos ajustados para toque de pared (placa transversal en muñeca)
// Aceleración lineal dinámica en 'g' (1.0g = gravedad) y giro en '°/s'
const float    UMBRAL_TOQUE_ACCEL_G    = 0.85f;   // Pico de frenado/empuje en pared
const float    UMBRAL_GIRO_PARED_DPS   = 145.0f;  // Rotación de cambio de dirección

// =========================================================================
// 3. OBJETOS Y REGISTROS DEL MPU-6050
// =========================================================================
#define SCREEN_WIDTH     128
#define SCREEN_HEIGHT    64
#define OLED_ADDRESS     0x3C

#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_SMPLRT_DIV   0x19
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_GYRO_CONFIG  0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_ACCEL_XOUT_H 0x3B

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
uint8_t mpuAddress = 0x68; // Se detecta automáticamente (0x68 o 0x69)

// =========================================================================
// 4. VARIABLES DE ESTADO DEL SISTEMA
// =========================================================================
uint32_t tiempoInicioPrograma = 0;
uint32_t tiempoInicioNado     = 0;
uint32_t tiempoUltimaVuelta   = 0;
uint32_t tiempoUltimoIMU      = 0;
uint32_t tiempoUltimaOLED     = 0;
uint32_t tiempoUltimaBat      = 0;

bool     sesionIniciada       = false;
uint16_t vueltas              = 0;
float    distanciaTotal       = 0.0f;
float    siguienteMeta        = META_PARCIAL_M;
float    tiempoUltimaVueltaS  = 0.0f;
uint32_t alertaMetaHasta      = 0;

// Detección en dos fases (Toque/Giro -> Empuje)
bool     faseToqueDetectada   = false;
uint32_t timestampFaseToque   = 0;
float    gravedadBaseG        = 1.0f;

// Máquina de estados no bloqueante para motor háptico
bool     motorEncendido       = false;
uint8_t  pulsosRestantes      = 0;
uint32_t duracionPulsoMs      = 0;
uint32_t pausaPulsoMs         = 180;
uint32_t timerMotor           = 0;
uint32_t finUltimaVibracion   = 0;

// Batería
int      porcentajeBateria    = 100;
float    voltajeBateria       = 4.20f;
bool     avisoBatBajaDado     = false;

// =========================================================================
// DRIVER I2C LIGERO PARA MPU-6050
// =========================================================================
void escribirRegistroMPU(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

bool iniciarMPU6050() {
  // Detectar si está en 0x68 (AD0 = GND) o 0x69 (AD0 = 3.3V)
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0) {
    mpuAddress = 0x68;
  } else {
    Wire.beginTransmission(0x69);
    if (Wire.endTransmission() == 0) {
      mpuAddress = 0x69;
    } else {
      return false;
    }
  }

  // Despertar sensor y usar reloj interno con PLL de eje X (0x01)
  escribirRegistroMPU(MPU_REG_PWR_MGMT_1, 0x01);
  delay(50);

  // Filtro pasa-bajos digital (DLPF ~44 Hz) para reducir ruido de brazada
  escribirRegistroMPU(MPU_REG_CONFIG, 0x03);

  // Tasa de muestreo = 1 kHz / (1 + 9) = 100 Hz
  escribirRegistroMPU(MPU_REG_SMPLRT_DIV, 0x09);

  // Escala Giroscopio: +-2000 dps (0x18 -> 16.4 LSB/dps)
  escribirRegistroMPU(MPU_REG_GYRO_CONFIG, 0x18);

  // Escala Acelerómetro: +-16g (0x18 -> 2048 LSB/g)
  escribirRegistroMPU(MPU_REG_ACCEL_CONFIG, 0x18);

  delay(20);
  return true;
}

bool leerMPU6050(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(mpuAddress, (uint8_t)14) != 14) return false;

  int16_t rawAx   = (Wire.read() << 8) | Wire.read();
  int16_t rawAy   = (Wire.read() << 8) | Wire.read();
  int16_t rawAz   = (Wire.read() << 8) | Wire.read();
  int16_t rawTemp = (Wire.read() << 8) | Wire.read();
  int16_t rawGx   = (Wire.read() << 8) | Wire.read();
  int16_t rawGy   = (Wire.read() << 8) | Wire.read();
  int16_t rawGz   = (Wire.read() << 8) | Wire.read();
  (void)rawTemp;

  // Conversión a unidades físicas (+-16g = 2048 LSB/g, +-2000 dps = 16.4 LSB/dps)
  ax = rawAx / 2048.0f;
  ay = rawAy / 2048.0f;
  az = rawAz / 2048.0f;

  gx = rawGx / 16.4f;
  gy = rawGy / 16.4f;
  gz = rawGz / 16.4f;

  return true;
}

// =========================================================================
// CONTROL HÁPTICO NO BLOQUEANTE
// =========================================================================
void activarVibracion(uint8_t pulsos, uint32_t duracionMs, uint32_t pausaMs = 180) {
  pulsosRestantes = pulsos;
  duracionPulsoMs = duracionMs;
  pausaPulsoMs    = pausaMs;
  motorEncendido  = true;
  timerMotor      = millis();
  digitalWrite(PIN_MOTOR_CTRL, HIGH);
}

void actualizarMotor() {
  if (pulsosRestantes == 0 && !motorEncendido) return;

  uint32_t ahora = millis();
  if (motorEncendido) {
    if (ahora - timerMotor >= duracionPulsoMs) {
      digitalWrite(PIN_MOTOR_CTRL, LOW);
      motorEncendido     = false;
      finUltimaVibracion = ahora;
      timerMotor         = ahora;
      if (pulsosRestantes > 0) pulsosRestantes--;
    }
  } else if (pulsosRestantes > 0) {
    if (ahora - timerMotor >= pausaPulsoMs) {
      digitalWrite(PIN_MOTOR_CTRL, HIGH);
      motorEncendido = true;
      timerMotor     = ahora;
    }
  }
}

// =========================================================================
// LECTURA DE BATERÍA (DIVISOR 100k / 100k EN D1)
// =========================================================================
void actualizarBateria() {
  uint32_t sumaMv = 0;
  for (int i = 0; i < 8; i++) {
    sumaMv += analogReadMilliVolts(PIN_ADC_BAT);
  }
  float vPin = (sumaMv / 8.0f) / 1000.0f;
  voltajeBateria = vPin * 2.0f; // Relación 1:2 del divisor R15/R16

  // Si está conectado solo por USB (sin batería), evitar lecturas erráticas
  if (voltajeBateria < 2.5f) {
    porcentajeBateria = 100;
    return;
  }

  // Curva aproximada LiPo 3.7V (3.40V = 0%, 4.20V = 100%)
  int pct = (int)((voltajeBateria - 3.40f) / (4.20f - 3.40f) * 100.0f);
  porcentajeBateria = constrain(pct, 0, 100);

  // Alerta háptica única si baja de 15% (~3.52V)
  if (porcentajeBateria <= 15 && !avisoBatBajaDado && sesionIniciada) {
    avisoBatBajaDado = true;
    activarVibracion(2, 120, 120);
  }
}

// =========================================================================
// CALIBRACIÓN INICIAL DE GRAVEDAD EN REPOSO
// =========================================================================
void calibrarGravedad() {
  float ax, ay, az, gx, gy, gz;
  float sumaMag = 0.0f;
  uint16_t muestrasValidas = 0;

  for (int i = 0; i < 50; i++) {
    if (leerMPU6050(ax, ay, az, gx, gy, gz)) {
      sumaMag += sqrtf(ax * ax + ay * ay + az * az);
      muestrasValidas++;
    }
    delay(10);
  }
  if (muestrasValidas > 0) {
    gravedadBaseG = sumaMag / muestrasValidas;
  }
}

// =========================================================================
// DETECCIÓN DE VUELTAS (TOQUE DE PARED + INMUNIDAD A MOTOR)
// =========================================================================
void procesarIMU() {
  uint32_t ahora = millis();

  // Bloqueo total mientras vibra el motor + 250 ms de asentamiento mecánico
  if (motorEncendido || (ahora - finUltimaVibracion < 250)) {
    faseToqueDetectada = false;
    return;
  }

  float ax, ay, az, gx, gy, gz;
  if (!leerMPU6050(ax, ay, az, gx, gy, gz)) return;

  float magAccelG  = sqrtf(ax * ax + ay * ay + az * az);
  float accelDinG  = fabsf(magAccelG - gravedadBaseG);
  float magGyroDps = sqrtf(gx * gx + gy * gy + gz * gz);

  // Verificar cooldown de alberca (evita contar brazadas como vueltas)
  if (ahora - tiempoUltimaVuelta < COOLDOWN_VUELTA_MS) return;

  // Fase 1: Impacto/frenado en pared o inicio rápido de giro
  if (!faseToqueDetectada) {
    if (accelDinG >= UMBRAL_TOQUE_ACCEL_G || magGyroDps >= UMBRAL_GIRO_PARED_DPS) {
      faseToqueDetectada = true;
      timestampFaseToque = ahora;
    }
  } else {
    // Si pasa demasiado tiempo sin completar el viraje, descartar falso positivo
    if (ahora - timestampFaseToque > VENTANA_GIRO_MS) {
      faseToqueDetectada = false;
      return;
    }

    // Fase 2: Confirmación de cambio de dirección (giro + impulso)
    if (magGyroDps >= (UMBRAL_GIRO_PARED_DPS * 0.85f) && accelDinG >= (UMBRAL_TOQUE_ACCEL_G * 0.70f)) {
      faseToqueDetectada = false;

      // Registrar vuelta completada
      vueltas++;
      distanciaTotal      = vueltas * DISTANCIA_VUELTA_M;
      tiempoUltimaVueltaS = (ahora - tiempoUltimaVuelta) / 1000.0f;
      tiempoUltimaVuelta  = ahora;

      // Verificar si se alcanzó meta parcial (cada 250 m)
      if (distanciaTotal >= siguienteMeta) {
        siguienteMeta  += META_PARCIAL_M;
        alertaMetaHasta = ahora + 3000;
        activarVibracion(3, 400, 200); // 3 pulsos largos
      } else {
        activarVibracion(1, 180, 0);   // 1 pulso corto de vuelta
      }
    }
  }
}

// =========================================================================
// INTERFAZ GRÁFICA OLED (128x64)
// =========================================================================
void actualizarPantalla() {
  uint32_t ahora = millis();
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // --- PANTALLA 1: CUENTA REGRESIVA DE PREPARACIÓN (10 s) ---
  if (!sesionIniciada) {
    uint32_t transcurrido = ahora - tiempoInicioPrograma;
    int segRestantes = (TIEMPO_PREPARACION_MS - transcurrido + 999) / 1000;
    if (segRestantes < 0) segRestantes = 0;

    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("SWIMCORE");
    display.setCursor(92, 0);
    display.print(porcentajeBateria);
    display.print("%");

    display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

    display.setCursor(16, 18);
    display.print("PREPARANDO NADO");

    display.setTextSize(3);
    display.setCursor(segRestantes >= 10 ? 38 : 48, 34);
    display.print(segRestantes);
    display.print("s");

    display.display();
    return;
  }

  // --- PANTALLA 2: SESIÓN ACTIVA DE NADO ---
  uint32_t tiempoNadoMs = ahora - tiempoInicioNado;
  uint32_t minutos      = tiempoNadoMs / 60000;
  uint32_t segundos     = (tiempoNadoMs % 60000) / 1000;
  uint32_t decimas      = (tiempoNadoMs % 1000) / 100;

  // Barra superior: Cronómetro + Porcentaje de batería (o aviso de meta)
  if (ahora < alertaMetaHasta) {
    display.fillRect(0, 0, 128, 12, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(8, 2);
    display.print("!META 250m CUMPLIDA!");
    display.setTextColor(SSD1306_WHITE);
  } else {
    display.setTextSize(1);
    display.setCursor(0, 1);
    if (minutos < 10) display.print("0");
    display.print(minutos);
    display.print(":");
    if (segundos < 10) display.print("0");
    display.print(segundos);
    display.print(".");
    display.print(decimas);

    // Batería alineada a la derecha
    display.setCursor(96, 1);
    display.print(porcentajeBateria);
    display.print("%");
    display.drawLine(0, 11, 127, 11, SSD1306_WHITE);
  }

  // Zona central: Distancia (izquierda) y Vueltas (derecha)
  display.setTextSize(1);
  display.setCursor(0, 15);
  display.print("DISTANCIA");
  display.setCursor(78, 15);
  display.print("VUELTAS");

  display.setTextSize(2);
  display.setCursor(0, 26);
  display.print((int)distanciaTotal);
  display.setTextSize(1);
  display.print("m");

  display.setTextSize(2);
  display.setCursor(82, 26);
  display.print(vueltas);

  // Zona inferior: Última vuelta y distancia restante a próxima meta
  display.drawLine(0, 48, 127, 48, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 53);
  display.print("Ult:");
  display.print(tiempoUltimaVueltaS, 1);
  display.print("s");

  int faltaMeta = (int)(siguienteMeta - distanciaTotal);
  display.setCursor(68, 53);
  display.print("Meta:-");
  display.print(faltaMeta);
  display.print("m");

  display.display();
}

// =========================================================================
// SETUP Y LOOP PRINCIPAL
// =========================================================================
void setup() {
  // 1. Apagar radios inalámbricos para máximo ahorro energético
  WiFi.mode(WIFI_OFF);
  btStop();

  // 2. Configurar pines
  pinMode(PIN_MOTOR_CTRL, OUTPUT);
  digitalWrite(PIN_MOTOR_CTRL, LOW);
  pinMode(PIN_IMU_INT, INPUT);
  analogReadResolution(12);

  Serial.begin(115200);

  // 3. Iniciar bus I2C en los pines del esquemático (D4=SDA, D5=SCL)
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000); // Fast Mode 400 kHz

  // 4. Iniciar pantalla OLED 0.96"
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    // Error OLED: 3 pulsos rápidos bloqueantes de diagnóstico
    for (int i = 0; i < 3; i++) {
      digitalWrite(PIN_MOTOR_CTRL, HIGH); delay(100);
      digitalWrite(PIN_MOTOR_CTRL, LOW);  delay(100);
    }
    while (1) delay(100);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(20, 28);
  display.print("INICIANDO MPU...");
  display.display();

  // 5. Iniciar MPU-6050 (100 Hz, +-16g, +-2000 dps)
  if (!iniciarMPU6050()) {
    display.clearDisplay();
    display.setCursor(10, 24);
    display.print("ERROR IMU MPU6050");
    display.setCursor(10, 36);
    display.print("Revisa SDA / SCL");
    display.display();
    while (1) {
      digitalWrite(PIN_MOTOR_CTRL, HIGH); delay(100);
      digitalWrite(PIN_MOTOR_CTRL, LOW);  delay(600);
    }
  }

  // 6. Calibración inicial y lectura de batería
  calibrarGravedad();
  actualizarBateria();

  // Confirmación háptica de encendido exitoso
  activarVibracion(1, 150, 0);
  tiempoInicioPrograma = millis();
}

void loop() {
  uint32_t ahora = millis();

  // 1. Actualizar máquina de estados del motor háptico
  actualizarMotor();

  // 2. Verificar transición de cuenta regresiva -> inicio de nado
  if (!sesionIniciada && (ahora - tiempoInicioPrograma >= TIEMPO_PREPARACION_MS)) {
    sesionIniciada     = true;
    tiempoInicioNado   = ahora;
    tiempoUltimaVuelta = ahora;
    activarVibracion(1, 500, 0); // Pulso largo de arranque
  }

  // 3. Muestreo del IMU a 100 Hz (solo durante sesión activa)
  if (sesionIniciada && (ahora - tiempoUltimoIMU >= MUESTREO_IMU_MS)) {
    tiempoUltimoIMU = ahora;
    procesarIMU();
  }

  // 4. Actualizar lectura de batería cada 5 segundos
  if (ahora - tiempoUltimaBat >= 5000) {
    tiempoUltimaBat = ahora;
    actualizarBateria();
  }

  // 5. Refrescar OLED a 10 Hz
  if (ahora - tiempoUltimaOLED >= REFRESCO_OLED_MS) {
    tiempoUltimaOLED = ahora;
    actualizarPantalla();
  }
}
