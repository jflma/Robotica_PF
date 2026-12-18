#include <Servo.h>
#include <EEPROM.h>
#include <math.h>
#if defined(__AVR__)
#include <avr/interrupt.h>
#endif

// ==========================================
// CONEXIONES DE PUERTOS PARA ARDUINO UNO / NANO (ARDUINO IDE)
// ==========================================
// Puente H (L298N - 2 llantas motrices al frente):
//   IN1 -> Pin D2   (Motor izquierdo +)
//   IN2 -> Pin D3   (Motor izquierdo -)
//   IN3 -> Pin D5   (Motor derecho +)
//   IN4 -> Pin D4   (Motor derecho -)
//
// Encoders ópticos tipo U (ARD-OPT10, 2 discos ranurados de 1 canal):
//   Encoder Izquierdo (DO) -> Pin D8   (VCC -> 5V, GND -> GND)
//   Encoder Derecho   (DO) -> Pin D7   (VCC -> 5V, GND -> GND)
//
// Sensor Ultrasónico HC-SR04 (montado sobre el servo al frente):
//   TRIG -> Pin D12
//   ECHO -> Pin D11  (MOVIDO de D7 a D11 para no chocar con el Encoder Derecho!)
//   VCC  -> 5V
//   GND  -> GND
//
// Servo estándar 180° (SG90 - cabeza giratoria del HC-SR04):
//   Señal (naranja/amarillo) -> Pin D9
//   VCC   (rojo)             -> 5V  (idealmente fuente externa 5V compartiendo GND)
//   GND   (marrón/negro)     -> GND
//
// Notas de uso en Arduino IDE (Monitor Serie a 9600 baud):
//   - Al encender/conectar por USB, imprime primero el mapa guardado en EEPROM.
//   - En los primeros 5 segundos puedes enviar:
//       'P' -> Pausar motores (modo seguro para leer mapa en la PC)
//       'M' -> Imprimir mapa ASCII y línea MAPDATA para leer_mapa_arduino.py
//       'T' -> Probar encoders en vivo (gira las ruedas con la mano para ver pulsos D8/D7)
//       'R' -> Iniciar recorrido ahora mismo
// ==========================================

// Pines de hardware
const int PIN_IN1     = 2;
const int PIN_IN2     = 3;
const int PIN_IN3     = 5;
const int PIN_IN4     = 4;
const int PIN_TRIG    = 12;
const int PIN_ENC_DER = 7;
const int PIN_ENC_IZQ = 8;
const int PIN_SERVO   = 9;
const int PIN_ECHO    = 11;

// Parámetros físicos de las ruedas y discos ranurados (ARD-OPT10)
const int   RANURAS_DISCO        = 20;     // Número de ranuras por disco (común: 20)
const float DIAMETRO_RUEDA_CM    = 6.5f;   // Diámetro real de la llanta en cm (6.5 cm típico TT)
const float ANCHO_EJES_CM        = 10.0f;  // Distancia centro-a-centro entre las 2 llantas (cm)
const float CM_POR_PULSO         = (3.14159265f * DIAMETRO_RUEDA_CM) / (float)RANURAS_DISCO;
const float OFFSET_SENSOR_CM     = 2.5f;   // Distancia del sensor frente al eje de las 2 llantas

// Respaldo de seguridad por tiempo si algún encoder falla o la rueda se traba
const float FALLBACK_MS_POR_CM    = 50.0f;
const float FALLBACK_MS_POR_GRADO = 8.3f;

// Parámetros de navegación y evasión
const float DISTANCIA_DETECCION_CM = 18.0f;  // Se detiene si hay obstáculo a <= 18 cm
const float DISTANCIA_LIBRE_CM     = 24.0f;  // Mínimo para considerar un lado disponible
const float PASO_AVANCE_CM         = 4.0f;   // Avance por paso entre lecturas (~4 pulsos)
const float MAX_RANGO_SENSOR_CM    = 150.0f;
const float RANGO_MAPEO_CM         = 120.0f;

// Ángulos del servo SG90 (si tu servo gira al revés, intercambia 170 y 10)
const int SERVO_CENTRO    = 90;
const int SERVO_IZQUIERDA = 180;
const int SERVO_DERECHA   = 30;

// Configuración del mapa en cuadrícula (20 x 16 = 320 celdas -> 80 bytes en EEPROM)
const float CELDA_CM   = 10.0f;   // 10 cm/celda = campo de 200 x 160 cm
const int   GRID_COLS  = 20;
const int   GRID_ROWS  = 16;
const float GRID_MIN_X = -(GRID_COLS * CELDA_CM) * 0.5f;
const float GRID_MIN_Y = -(GRID_ROWS * CELDA_CM) * 0.5f;
const int   GRID_BYTES = (GRID_COLS * GRID_ROWS) / 4;

const uint8_t CELDA_DESCONOCIDA = 0;
const uint8_t CELDA_LIBRE       = 1;
const uint8_t CELDA_OBSTACULO   = 2;

const int EEPROM_MAGIC_0 = 0;
const int EEPROM_MAGIC_1 = 1;
const int EEPROM_COLS    = 2;
const int EEPROM_ROWS    = 3;
const int EEPROM_DATA    = 4;

// ==========================================
// LECTURA DE ENCODERS ARD-OPT10 (D8 IZQ, D7 DER)
// ==========================================
// Arduino Uno/Nano no tiene attachInterrupt() en D7/D8, por eso usamos
// Pin Change Interrupts (PCINT) en ATmega328P + antirrebote de 1.5 ms.
// En otras placas Arduino, se usa lectura rápida (polling) como respaldo.
volatile unsigned long pulsosEncIzq = 0;
volatile unsigned long pulsosEncDer = 0;
volatile unsigned long ultimoPulsoIzqUs = 0;
volatile unsigned long ultimoPulsoDerUs = 0;
volatile uint8_t estadoAntIzq = LOW;
volatile uint8_t estadoAntDer = LOW;
const unsigned long ANTIRREBOTE_ENC_US = 1500UL;

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
ISR(PCINT0_vect) {
  // Pin D8 = PB0 (PCINT0) -> Encoder Izquierdo
  uint8_t actual = (PINB & (1 << PB0)) ? HIGH : LOW;
  if (actual == HIGH && estadoAntIzq == LOW) {
    unsigned long ahora = micros();
    if (ahora - ultimoPulsoIzqUs >= ANTIRREBOTE_ENC_US) {
      pulsosEncIzq++;
      ultimoPulsoIzqUs = ahora;
    }
  }
  estadoAntIzq = actual;
}

ISR(PCINT2_vect) {
  // Pin D7 = PD7 (PCINT23) -> Encoder Derecho
  uint8_t actual = (PIND & (1 << PD7)) ? HIGH : LOW;
  if (actual == HIGH && estadoAntDer == LOW) {
    unsigned long ahora = micros();
    if (ahora - ultimoPulsoDerUs >= ANTIRREBOTE_ENC_US) {
      pulsosEncDer++;
      ultimoPulsoDerUs = ahora;
    }
  }
  estadoAntDer = actual;
}
#endif

void configurarEncoders() {
  pinMode(PIN_ENC_IZQ, INPUT_PULLUP);
  pinMode(PIN_ENC_DER, INPUT_PULLUP);
  estadoAntIzq = (uint8_t)digitalRead(PIN_ENC_IZQ);
  estadoAntDer = (uint8_t)digitalRead(PIN_ENC_DER);

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  cli();
  PCICR |= (1 << PCIE0) | (1 << PCIE2); // Habilita PCINT en Puerto B (D8) y Puerto D (D7)
  PCMSK0 |= (1 << PCINT0);              // D8
  PCMSK2 |= (1 << PCINT23);             // D7
  sei();
#endif
}

void actualizarEncodersPolling() {
#if !defined(__AVR_ATmega328P__) && !defined(__AVR_ATmega168__)
  uint8_t actIzq = (uint8_t)digitalRead(PIN_ENC_IZQ);
  if (actIzq == HIGH && estadoAntIzq == LOW) {
    unsigned long ahora = micros();
    if (ahora - ultimoPulsoIzqUs >= ANTIRREBOTE_ENC_US) {
      pulsosEncIzq++;
      ultimoPulsoIzqUs = ahora;
    }
  }
  estadoAntIzq = actIzq;

  uint8_t actDer = (uint8_t)digitalRead(PIN_ENC_DER);
  if (actDer == HIGH && estadoAntDer == LOW) {
    unsigned long ahora = micros();
    if (ahora - ultimoPulsoDerUs >= ANTIRREBOTE_ENC_US) {
      pulsosEncDer++;
      ultimoPulsoDerUs = ahora;
    }
  }
  estadoAntDer = actDer;
#endif
}

void leerPulsosSeguros(unsigned long &izq, unsigned long &der) {
  noInterrupts();
  izq = pulsosEncIzq;
  der = pulsosEncDer;
  interrupts();
}

// ==========================================
// CLASE MAPA EN EEPROM (80 BYTES)
// ==========================================
class MapaEEPROM {
  private:
    uint8_t buffer[GRID_BYTES];

    int indiceCelda(int fila, int col) const {
      return fila * GRID_COLS + col;
    }

  public:
    void limpiarEnMemoria() {
      for (int i = 0; i < GRID_BYTES; i++) {
        buffer[i] = 0;
      }
    }

    void inicializarEEPROM() {
      limpiarEnMemoria();
      EEPROM.update(EEPROM_MAGIC_0, 'M');
      EEPROM.update(EEPROM_MAGIC_1, 'P');
      EEPROM.update(EEPROM_COLS, (uint8_t)GRID_COLS);
      EEPROM.update(EEPROM_ROWS, (uint8_t)GRID_ROWS);
      for (int i = 0; i < GRID_BYTES; i++) {
        EEPROM.update(EEPROM_DATA + i, 0);
      }
    }

    bool cargarDesdeEEPROM() {
      if (EEPROM.read(EEPROM_MAGIC_0) != 'M' || EEPROM.read(EEPROM_MAGIC_1) != 'P') {
        limpiarEnMemoria();
        return false;
      }
      if (EEPROM.read(EEPROM_COLS) != GRID_COLS || EEPROM.read(EEPROM_ROWS) != GRID_ROWS) {
        limpiarEnMemoria();
        return false;
      }
      for (int i = 0; i < GRID_BYTES; i++) {
        buffer[i] = EEPROM.read(EEPROM_DATA + i);
      }
      return true;
    }

    uint8_t obtenerCelda(int fila, int col) const {
      if (fila < 0 || fila >= GRID_ROWS || col < 0 || col >= GRID_COLS) {
        return CELDA_DESCONOCIDA;
      }
      int idx = indiceCelda(fila, col);
      int byteIdx = idx >> 2;
      int shift = (idx & 0x03) * 2;
      return (buffer[byteIdx] >> shift) & 0x03;
    }

    void fijarCelda(int fila, int col, uint8_t estado) {
      if (fila < 0 || fila >= GRID_ROWS || col < 0 || col >= GRID_COLS) {
        return;
      }
      int idx = indiceCelda(fila, col);
      int byteIdx = idx >> 2;
      int shift = (idx & 0x03) * 2;
      uint8_t mask = (uint8_t)(0x03 << shift);
      uint8_t nuevoByte = (uint8_t)((buffer[byteIdx] & ~mask) | ((estado & 0x03) << shift));
      if (nuevoByte != buffer[byteIdx]) {
        buffer[byteIdx] = nuevoByte;
        EEPROM.update(EEPROM_DATA + byteIdx, nuevoByte);
      }
    }

    bool cmACelda(float xCm, float yCm, int &fila, int &col) const {
      col = (int)floorf((xCm - GRID_MIN_X) / CELDA_CM);
      fila = (int)floorf((yCm - GRID_MIN_Y) / CELDA_CM);
      return (col >= 0 && col < GRID_COLS && fila >= 0 && fila < GRID_ROWS);
    }

    void registrarLectura(float sxCm, float syCm, float angMundoDeg, float distCm) {
      float rad = angMundoDeg * (3.14159265f / 180.0f);
      float cosA = cosf(rad);
      float sinA = sinf(rad);
      float alcance = (distCm < RANGO_MAPEO_CM) ? distCm : RANGO_MAPEO_CM;

      for (float d = 0.0f; d < (alcance - 2.0f); d += (CELDA_CM * 0.5f)) {
        int f, c;
        if (cmACelda(sxCm + d * cosA, syCm + d * sinA, f, c)) {
          if (obtenerCelda(f, c) == CELDA_DESCONOCIDA) {
            fijarCelda(f, c, CELDA_LIBRE);
          }
        }
      }

      if (distCm <= RANGO_MAPEO_CM) {
        int f, c;
        if (cmACelda(sxCm + distCm * cosA, syCm + distCm * sinA, f, c)) {
          fijarCelda(f, c, CELDA_OBSTACULO);
        }
      }
    }

    void imprimirPorSerial() const {
      Serial.println();
      Serial.println(F("=== MAPA GUARDADO EN EEPROM (20x16) ==="));
      Serial.println(F("Leyenda: '.' = Libre | '#' = Obstaculo | '?' = Sin explorar"));
      for (int fila = GRID_ROWS - 1; fila >= 0; fila--) {
        int yCm = (int)(GRID_MIN_Y + fila * CELDA_CM);
        if (yCm >= 0 && yCm < 100) Serial.print(' ');
        if (yCm > -100 && yCm < 0) Serial.print(' ');
        if (yCm >= 0 && yCm < 10) Serial.print(' ');
        Serial.print(yCm);
        Serial.print(F(" | "));
        for (int col = 0; col < GRID_COLS; col++) {
          uint8_t val = obtenerCelda(fila, col);
          char ch = (val == CELDA_OBSTACULO) ? '#' : ((val == CELDA_LIBRE) ? '.' : '?');
          Serial.print(ch);
          Serial.print(' ');
        }
        Serial.println();
      }
      Serial.println(F("      ----------------------------------------"));

      Serial.print(F("MAPDATA:"));
      Serial.print(GRID_COLS);
      Serial.print(',');
      Serial.print(GRID_ROWS);
      Serial.print(',');
      Serial.print((int)CELDA_CM);
      Serial.print(':');
      for (int i = 0; i < GRID_BYTES; i++) {
        if (buffer[i] < 0x10) Serial.print('0');
        Serial.print(buffer[i], HEX);
      }
      Serial.println();
      Serial.println();
    }
};

// ==========================================
// CLASE SENSOR ULTRASÓNICO HC-SR04 + SERVO
// ==========================================
class SensorUltrasonicoServo {
  private:
    Servo miServo;
    int pinServo;
    int pinTrig;
    int pinEcho;
    int anguloActual;

    float pingSimpleCm() {
      digitalWrite(pinTrig, LOW);
      delayMicroseconds(2);
      digitalWrite(pinTrig, HIGH);
      delayMicroseconds(10);
      digitalWrite(pinTrig, LOW);

      unsigned long duracion = pulseIn(pinEcho, HIGH, 25000UL);
      if (duracion == 0) {
        return MAX_RANGO_SENSOR_CM;
      }
      float cm = (duracion * 0.0343f) * 0.5f;
      return (cm > MAX_RANGO_SENSOR_CM) ? MAX_RANGO_SENSOR_CM : cm;
    }

  public:
    SensorUltrasonicoServo(int pServo, int pTrig, int pEcho) {
      pinServo = pServo;
      pinTrig = pTrig;
      pinEcho = pEcho;
      anguloActual = SERVO_CENTRO;
    }

    void iniciar() {
      pinMode(pinTrig, OUTPUT);
      pinMode(pinEcho, INPUT);
      digitalWrite(pinTrig, LOW);

      miServo.attach(pinServo);
      moverServo(SERVO_CENTRO, 300);
    }

    int getAngulo() const {
      return anguloActual;
    }

    void moverServo(int angulo, unsigned long pausaMs = 320) {
      if (angulo < 0) angulo = 0;
      if (angulo > 180) angulo = 180;
      anguloActual = angulo;
      miServo.write(anguloActual);
      delay(pausaMs);
    }

    float medirDistanciaCm() {
      float a = pingSimpleCm();
      delay(15);
      float b = pingSimpleCm();
      delay(15);
      float c = pingSimpleCm();

      if (a > b) { float t = a; a = b; b = t; }
      if (b > c) { float t = b; b = c; c = t; }
      if (a > b) { float t = a; a = b; b = t; }
      return b;
    }
};

// ==========================================
// CLASE VEHÍCULO CON ODOMETRÍA REAL POR ENCODERS
// ==========================================
class Vehiculo {
  private:
    bool avanceActivo = false;
    unsigned long ultimoIzq = 0, ultimoDer = 0;
    int in1, in2, in3, in4;
    float offsetSensorX;

    // Odometría real basada en pulsos de los 2 encoders (cm y grados CCW desde +X)
    float x;
    float y;
    float angulo;

    void motoresAdelante() {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
      digitalWrite(in3, HIGH);
      digitalWrite(in4, LOW);
    }

    void motoresAtras() {
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
      digitalWrite(in3, LOW);
      digitalWrite(in4, HIGH);
    }

    void motoresGiroDerecha() {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
      digitalWrite(in3, LOW);
      digitalWrite(in4, HIGH);
    }

    void motoresGiroIzquierda() {
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
      digitalWrite(in3, HIGH);
      digitalWrite(in4, LOW);
    }

    void esperarPulsos(
      float pulsosObjetivo,
      unsigned long timeoutMs,
      unsigned long &deltaIzq,
      unsigned long &deltaDer
    ) {
      unsigned long inicioIzq, inicioDer;
      leerPulsosSeguros(inicioIzq, inicioDer);
      unsigned long t0 = millis();

      while (millis() - t0 < timeoutMs) {
        actualizarEncodersPolling();
        unsigned long actIzq, actDer;
        leerPulsosSeguros(actIzq, actDer);
        deltaIzq = actIzq - inicioIzq;
        deltaDer = actDer - inicioDer;

        float promedio = (float)(deltaIzq + deltaDer) * 0.5f;
        if (promedio >= pulsosObjetivo) {
          break;
        }
        delayMicroseconds(150);
      }
    }

    void actualizarOdometriaRecta(float distIzqCm, float distDerCm) {
      float distCentro = (distIzqCm + distDerCm) * 0.5f;
      float dThetaRad = (distDerCm - distIzqCm) / ANCHO_EJES_CM;
      float angMedioRad = (angulo * (3.14159265f / 180.0f)) + (dThetaRad * 0.5f);

      x += distCentro * cosf(angMedioRad);
      y += distCentro * sinf(angMedioRad);
      angulo += dThetaRad * (180.0f / 3.14159265f);
    }

  public:
    Vehiculo(int p1, int p2, int p3, int p4, float offSensorX) {
      in1 = p1;
      in2 = p2;
      in3 = p3;
      in4 = p4;
      offsetSensorX = offSensorX;
      x = 0.0f;
      y = 0.0f;
      angulo = 0.0f;
    }

    void iniciar() {
      pinMode(in1, OUTPUT);
      pinMode(in2, OUTPUT);
      pinMode(in3, OUTPUT);
      pinMode(in4, OUTPUT);
      configurarEncoders();
      detener();
    }

    float getX() const { return x; }
    float getY() const { return y; }
    float getAngulo() const { return angulo; }

    void getPosicionSensor(float &sx, float &sy) const {
      float rad = angulo * (3.14159265f / 180.0f);
      sx = x + offsetSensorX * cosf(rad);
      sy = y + offsetSensorX * sinf(rad);
    }

    void actualizarAvanceContinuo() {
      if (!avanceActivo) return;
      actualizarEncodersPolling();
      unsigned long izq, der;
      leerPulsosSeguros(izq, der);
      actualizarOdometriaRecta((izq - ultimoIzq) * CM_POR_PULSO,
                              (der - ultimoDer) * CM_POR_PULSO);
      ultimoIzq = izq;
      ultimoDer = der;
    }

    void avanzarContinuo() {
      if (avanceActivo) return;
      leerPulsosSeguros(ultimoIzq, ultimoDer);
      avanceActivo = true;
      motoresAdelante();
    }

    // Frenado activo electromagnético
    void detener() {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, HIGH);
      digitalWrite(in3, HIGH);
      digitalWrite(in4, HIGH);
      delay(80);

      digitalWrite(in1, LOW);
      digitalWrite(in2, LOW);
      digitalWrite(in3, LOW);
      digitalWrite(in4, LOW);
      actualizarAvanceContinuo();
      avanceActivo = false;
    }

    void avanzarCm(float cm) {
      float pulsosObj = cm / CM_POR_PULSO;
      unsigned long timeoutMs = (unsigned long)(cm * FALLBACK_MS_POR_CM * 2.5f) + 350UL;
      unsigned long dIzq = 0, dDer = 0;

      motoresAdelante();
      esperarPulsos(pulsosObj, timeoutMs, dIzq, dDer);
      detener();

      if (dIzq == 0 && dDer == 0) {
        // Si ningún encoder marcó pulso (p. ej. disco desconectado), usa distancia estimada
        actualizarOdometriaRecta(cm, cm);
      } else {
        actualizarOdometriaRecta((float)dIzq * CM_POR_PULSO, (float)dDer * CM_POR_PULSO);
      }
    }

    void retrocederCm(float cm) {
      float pulsosObj = cm / CM_POR_PULSO;
      unsigned long timeoutMs = (unsigned long)(cm * FALLBACK_MS_POR_CM * 2.5f) + 350UL;
      unsigned long dIzq = 0, dDer = 0;

      motoresAtras();
      esperarPulsos(pulsosObj, timeoutMs, dIzq, dDer);
      detener();

      if (dIzq == 0 && dDer == 0) {
        actualizarOdometriaRecta(-cm, -cm);
      } else {
        actualizarOdometriaRecta(-((float)dIzq * CM_POR_PULSO), -((float)dDer * CM_POR_PULSO));
      }
    }

    void girarAngulo(float grados) {
      // positivo = derecha (horario, angulo disminuye); negativo = izquierda (antihorario)
      float absGrados = fabsf(grados);
      float arcoCm = (absGrados * (3.14159265f / 180.0f)) * (ANCHO_EJES_CM * 0.5f);
      float pulsosObj = arcoCm / CM_POR_PULSO;
      unsigned long timeoutMs = (unsigned long)(absGrados * FALLBACK_MS_POR_GRADO * 2.5f) + 400UL;
      unsigned long dIzq = 0, dDer = 0;

      if (grados > 0.0f) {
        motoresGiroDerecha();
      } else {
        motoresGiroIzquierda();
      }
      esperarPulsos(pulsosObj, timeoutMs, dIzq, dDer);
      detener();

      float anguloRealDeg = absGrados;
      if (dIzq > 0 || dDer > 0) {
        float arcoRealCm = ((float)(dIzq + dDer) * 0.5f) * CM_POR_PULSO;
        anguloRealDeg = (arcoRealCm / (ANCHO_EJES_CM * 0.5f)) * (180.0f / 3.14159265f);
      }
      if (grados > 0.0f) {
        angulo -= anguloRealDeg;
      } else {
        angulo += anguloRealDeg;
      }
    }

    void girarDerecha90() {
      girarAngulo(120.0f);
    }

    void girarIzquierda90() {
      girarAngulo(-120.0f);
    }

    void girar180() {
      girarAngulo(180.0f);
    }
};

// ==========================================
// INSTANCIAS GLOBALES Y MODO PRUEBA
// ==========================================
Vehiculo robot(PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4, OFFSET_SENSOR_CM);
SensorUltrasonicoServo sensor(PIN_SERVO, PIN_TRIG, PIN_ECHO);
MapaEEPROM mapa;

bool modoSoloLectura = false;
bool modoTestEncoders = false;

// Registro persistente del ultimo encuentro y acumulados (despues del mapa).
const int EEPROM_REG = EEPROM_DATA + GRID_BYTES;
struct Registro {
  uint16_t magic;
  unsigned long encuentros, girosIzq, girosDer, pulsosIzq, pulsosDer;
  float totalCm, x, y, orientacion, frente, izquierda, derecha, giroEstimado;
  char decision;
};
Registro reg = {};
unsigned long baseIzq = 0, baseDer = 0;
bool nuevoEncuentro = true;

void reiniciarRegistro() {
  reg = Registro();
  reg.magic = 0x5247;
  leerPulsosSeguros(baseIzq, baseDer);
  nuevoEncuentro = true;
  EEPROM.put(EEPROM_REG, reg);
}

void imprimirRegistro() {
  if (reg.magic != 0x5247 || reg.encuentros == 0) {
    Serial.println(F("Sin encuentros registrados.")); return;
  }
  Serial.println(F("=== ULTIMO ENCUENTRO ==="));
  Serial.print(F("Encuentro: ")); Serial.println(reg.encuentros);
  Serial.print(F("Pulsos IZQ: ")); Serial.println(reg.pulsosIzq);
  Serial.print(F("Pulsos DER: ")); Serial.println(reg.pulsosDer);
  Serial.print(F("Vueltas IZQ: ")); Serial.println((float)reg.pulsosIzq / RANURAS_DISCO, 2);
  Serial.print(F("Vueltas DER: ")); Serial.println((float)reg.pulsosDer / RANURAS_DISCO, 2);
  Serial.print(F("Tramo cm: ")); Serial.println(((float)reg.pulsosIzq + reg.pulsosDer)*0.5f*CM_POR_PULSO, 2);
  Serial.print(F("Avance acumulado hasta encuentro cm: ")); Serial.println(reg.totalCm, 2);
  Serial.print(F("X: ")); Serial.println(reg.x);
  Serial.print(F("Y: ")); Serial.println(reg.y);
  Serial.print(F("Orientacion previa: ")); Serial.println(reg.orientacion);
  Serial.print(F("Frente cm: ")); Serial.println(reg.frente);
  Serial.print(F("Izquierda cm: ")); Serial.println(reg.izquierda);
  Serial.print(F("Derecha cm: ")); Serial.println(reg.derecha);
  Serial.print(F("Decision (I/D/S): ")); Serial.println(reg.decision);
  Serial.print(F("Cambio de angulo estimado: ")); Serial.println(reg.giroEstimado);
  Serial.print(F("Maniobras izquierda: ")); Serial.println(reg.girosIzq);
  Serial.print(F("Maniobras derecha: ")); Serial.println(reg.girosDer);
}

float medirYMapear() {
  float dist = sensor.medirDistanciaCm();
  robot.actualizarAvanceContinuo();
  float sx, sy;
  robot.getPosicionSensor(sx, sy);
  float angMundo = robot.getAngulo() + (float)(sensor.getAngulo() - SERVO_CENTRO);
  mapa.registrarLectura(sx, sy, angMundo, dist);
  return dist;
}

void decidirYEvadir(float frente) {
  robot.detener();
  if (nuevoEncuentro) {
    unsigned long izq, der;
    leerPulsosSeguros(izq, der);
    reg.pulsosIzq = izq - baseIzq;
    reg.pulsosDer = der - baseDer;
    reg.totalCm += ((float)reg.pulsosIzq + reg.pulsosDer)*0.5f*CM_POR_PULSO;
    reg.encuentros++;
    reg.x = robot.getX(); reg.y = robot.getY();
    reg.orientacion = robot.getAngulo(); reg.frente = frente;
    nuevoEncuentro = false;
  }
  float antes = robot.getAngulo();
  reg.decision = 'S';

  // 1. Revisar primero la izquierda
  sensor.moverServo(SERVO_IZQUIERDA, 340);
  float distIzq = medirYMapear();
  delay(200);

  // 2. Revisar luego la derecha
  sensor.moverServo(SERVO_DERECHA, 400);
  float distDer = medirYMapear();
  delay(200);

  // 3. Regresar servo al frente
  sensor.moverServo(SERVO_CENTRO, 300);

  Serial.print(F("[EVASION] Pos=("));
  Serial.print(robot.getX(), 1);
  Serial.print(',');
  Serial.print(robot.getY(), 1);
  Serial.print(F(") Ang="));
  Serial.print(robot.getAngulo(), 0);
  Serial.print(F(" | Izq="));
  Serial.print(distIzq, 1);
  Serial.print(F(" cm | Der="));
  Serial.print(distDer, 1);
  Serial.println(F(" cm"));

  reg.izquierda = distIzq; reg.derecha = distDer;
  bool izqLibre = (distIzq >= DISTANCIA_LIBRE_CM);
  bool derLibre = (distDer >= DISTANCIA_LIBRE_CM);

  if (izqLibre) {
    Serial.println(F("  => Girando IZQUIERDA 120"));
    reg.decision = 'I'; reg.girosIzq++;
    robot.girarIzquierda90();
  } else if (derLibre) {
    Serial.println(F("  => Girando DERECHA 120"));
    reg.decision = 'D'; reg.girosDer++;
    robot.girarDerecha90();
  } else if (distIzq > distDer && distIzq > DISTANCIA_DETECCION_CM) {
    Serial.println(F("  => Mas espacio a IZQUIERDA, girando 120"));
    reg.decision = 'I'; reg.girosIzq++;
    robot.girarIzquierda90();
  } else if (distDer > DISTANCIA_DETECCION_CM) {
    Serial.println(F("  => Mas espacio a DERECHA, girando 120"));
    reg.decision = 'D'; reg.girosDer++;
    robot.girarDerecha90();
  } else {
    Serial.println(F("  => Callejon sin salida, esperando"));
    robot.detener();
  }

  reg.giroEstimado = robot.getAngulo() - antes;
  leerPulsosSeguros(baseIzq, baseDer);
  EEPROM.put(EEPROM_REG, reg);
  imprimirRegistro();
  delay(150);
}

// ==========================================
// SETUP Y LOOP
// ==========================================
void setup() {
  Serial.begin(9600);
  robot.iniciar();
  sensor.iniciar();
  EEPROM.get(EEPROM_REG, reg);

  delay(1200);
  Serial.println(F("=== CARRO 2WD + ARD-OPT10 ENCODERS + HC-SR04 + EEPROM ==="));
  if (mapa.cargarDesdeEEPROM()) {
    Serial.println(F("Mapa previo encontrado en EEPROM:"));
    mapa.imprimirPorSerial();
    imprimirRegistro();
  } else {
    Serial.println(F("EEPROM sin mapa previo."));
  }

  Serial.println(F("5s espera -> 'P' pausar | 'M' mapa | 'T' probar encoders | 'R' iniciar ya"));
  unsigned long inicioEspera = millis();
  while (millis() - inicioEspera < 5000UL) {
    if (Serial.available() > 0) {
      char cmd = (char)Serial.read();
      if (cmd == 'P' || cmd == 'p' || cmd == 'M' || cmd == 'm') {
        modoSoloLectura = true;
        Serial.println(F("Modo lectura activado. Envia 'M' (mapa), 'T' (test encoders) o 'R' (correr)."));
        break;
      }
      if (cmd == 'T' || cmd == 't') {
        modoSoloLectura = true;
        modoTestEncoders = true;
        Serial.println(F("Modo TEST ENCODERS: gira las llantas con la mano (envia 'P' para salir)."));
        break;
      }
      if (cmd == 'R' || cmd == 'r') {
        break;
      }
    }
    delay(20);
  }

  if (!modoSoloLectura) {
    Serial.println(F("Iniciando exploracion con odometria por encoders..."));
    mapa.inicializarEEPROM();
    reiniciarRegistro();
    delay(500);
  }
}

void loop() {
  if (modoSoloLectura) {
    if (modoTestEncoders) {
      static unsigned long ultimoPrint = 0;
      actualizarEncodersPolling();
      if (millis() - ultimoPrint >= 400UL) {
        ultimoPrint = millis();
        unsigned long izq, der;
        leerPulsosSeguros(izq, der);
        Serial.print(F("Encoder IZQ (D8): "));
        Serial.print(izq);
        Serial.print(F(" pulsos ("));
        Serial.print((float)izq * CM_POR_PULSO, 1);
        Serial.print(F(" cm) | Encoder DER (D7): "));
        Serial.print(der);
        Serial.print(F(" pulsos ("));
        Serial.print((float)der * CM_POR_PULSO, 1);
        Serial.println(F(" cm)"));
      }
    }

    if (Serial.available() > 0) {
      char cmd = (char)Serial.read();
      if (cmd == 'M' || cmd == 'm') {
        modoTestEncoders = false;
        mapa.cargarDesdeEEPROM();
        mapa.imprimirPorSerial();
    imprimirRegistro();
      } else if (cmd == 'T' || cmd == 't') {
        modoTestEncoders = true;
        Serial.println(F("Modo TEST ENCODERS activado (envia 'P' para pausar)."));
      } else if (cmd == 'P' || cmd == 'p') {
        modoTestEncoders = false;
        Serial.println(F("Pausado. Envia 'M', 'T' o 'R'."));
      } else if (cmd == 'R' || cmd == 'r') {
        modoSoloLectura = false;
        modoTestEncoders = false;
        mapa.inicializarEEPROM();
    reiniciarRegistro();
        Serial.println(F("Iniciando exploracion..."));
        delay(500);
      }
    }
    delay(20);
    return;
  }

  if (Serial.available() > 0) {
    char cmd = (char)Serial.read();
    if (cmd == 'P' || cmd == 'p' || cmd == 'M' || cmd == 'm') {
      robot.detener();
      modoSoloLectura = true;
      mapa.imprimirPorSerial();
    imprimirRegistro();
      return;
    }
  }

  static unsigned long ultimaMedicion = 0;
  robot.actualizarAvanceContinuo();
  if (millis() - ultimaMedicion < 60UL) return;
  ultimaMedicion = millis();
  float distFrente = medirYMapear();
  if (distFrente <= DISTANCIA_DETECCION_CM) {
    decidirYEvadir(distFrente);
  } else {
    nuevoEncuentro = true;
    robot.avanzarContinuo();
  }
}
