#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ============================================
// PANTALLA LCD I2C
// ============================================

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ============================================
// CONFIGURACION DE PINES
// ============================================

const byte NUM_CAJONES = 4;

// Sensores ultrasonicos
const byte TRIG[4] = {2, 4, 6, 8};
const byte ECHO[4] = {3, 5, 7, 9};

// Sensores infrarrojos independientes
const byte IR_ENTRADA = 10;
const byte IR_SALIDA = A0;

// Servomotores
const byte PIN_SERVO_ENTRADA = 11;
const byte PIN_SERVO_SALIDA = 12;

Servo servoEntrada;
Servo servoSalida;

// ============================================
// CONFIGURACION DE INFRARROJOS
// ============================================

// LOW = sensor detectando vehiculo
// Cambiar a HIGH si el sensor funciona al reves

const byte IR_ENTRADA_ACTIVO = LOW;
const byte IR_SALIDA_ACTIVO = LOW;

// ============================================
// ANGULOS DE LOS SERVOMOTORES
// ============================================

const int ENTRADA_CERRADA = 0;
const int ENTRADA_ABIERTA = 90;

const int SALIDA_CERRADA = 0;
const int SALIDA_ABIERTA = 90;

// ============================================
// DISTANCIAS DE DETECCION EN CM
// ============================================

const float DIST_OCUPADO = 10.0;
const float DIST_LIBRE = 12.0;

// ============================================
// TEMPORIZADORES EN MILISEGUNDOS
// ============================================

const unsigned long TIEMPO_ENTRADA = 2000;
const unsigned long TIEMPO_SALIDA = 2000;

const unsigned long INTERVALO_SENSOR = 60;
const unsigned long INTERVALO_LCD = 250;
const unsigned long INTERVALO_SERIAL = 1000;

// ============================================
// VARIABLES DE LOS CAJONES
// ============================================

enum EstadoCajon {
  DESCONOCIDO,
  LIBRE,
  OCUPADO
};

EstadoCajon estado[4];
EstadoCajon candidato[4];

byte confirmaciones[4] = {0};

float distancia[4] = {0};

byte cuposLibres = 0;
byte cuposOcupados = 0;
byte cuposDesconocidos = 4;

byte sensorActual = 0;

// ============================================
// VARIABLES DE LAS PUERTAS
// ============================================

bool entradaAbierta = false;
bool salidaAbierta = false;

bool detectarEntrada = false;
bool detectarSalida = false;

unsigned long deteccionEntrada = 0;
unsigned long deteccionSalida = 0;

// ============================================
// VARIABLES DE TIEMPO
// ============================================

unsigned long ultimoSensor = 0;
unsigned long ultimoLCD = 0;
unsigned long ultimoSerial = 0;

int ultimoCupoLCD = -1;
int ultimoEstadoLCD = -1;

// ============================================
// CONFIGURACION INICIAL
// ============================================

void setup() {

  Serial.begin(9600);

  // Configurar sensores ultrasonicos
  for (byte i = 0; i < NUM_CAJONES; i++) {

    pinMode(TRIG[i], OUTPUT);
    pinMode(ECHO[i], INPUT);

    digitalWrite(TRIG[i], LOW);

    estado[i] = DESCONOCIDO;
    candidato[i] = DESCONOCIDO;
  }

  // Configurar sensores infrarrojos
  pinMode(IR_ENTRADA, INPUT_PULLUP);
  pinMode(IR_SALIDA, INPUT_PULLUP);

  // Configurar servomotores
  servoEntrada.attach(PIN_SERVO_ENTRADA);
  servoSalida.attach(PIN_SERVO_SALIDA);

  // Ambas puertas comienzan cerradas
  servoEntrada.write(ENTRADA_CERRADA);
  servoSalida.write(SALIDA_CERRADA);

  entradaAbierta = false;
  salidaAbierta = false;

  // Inicializar pantalla LCD
  Wire.begin();

  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("ESTACIONAMIENTO");

  lcd.setCursor(0, 1);
  lcd.print("INICIANDO...");

  Serial.println(F("=========================="));
  Serial.println(F("ESTACIONAMIENTO AUTOMATICO"));
  Serial.println(F("ARDUINO UNO"));
  Serial.println(F("=========================="));
}

// ============================================
// PROGRAMA PRINCIPAL
// ============================================

void loop() {

  unsigned long ahora = millis();

  // Leer un ultrasonico cada 60 ms
  if (ahora - ultimoSensor >= INTERVALO_SENSOR) {

    ultimoSensor = ahora;

    actualizarCajon(sensorActual);

    sensorActual++;

    if (sensorActual >= NUM_CAJONES) {
      sensorActual = 0;
    }
  }

  // Contar espacios disponibles
  contarCajones();

  // Leer ambos sensores infrarrojos
  detectarEntrada =
    digitalRead(IR_ENTRADA) == IR_ENTRADA_ACTIVO;

  detectarSalida =
    digitalRead(IR_SALIDA) == IR_SALIDA_ACTIVO;

  // Control independiente de las puertas
  controlarEntrada();
  controlarSalida();

  // Actualizar pantalla LCD
  if (ahora - ultimoLCD >= INTERVALO_LCD) {

    ultimoLCD = ahora;

    actualizarLCD();
  }

  // Actualizar monitor serial
  if (ahora - ultimoSerial >= INTERVALO_SERIAL) {

    ultimoSerial = ahora;

    mostrarSerial();
  }
}

// ============================================
// MEDICION DE DISTANCIA ULTRASONICA
// ============================================

float medirDistancia(byte sensor) {

  digitalWrite(TRIG[sensor], LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG[sensor], HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG[sensor], LOW);

  unsigned long duracion = pulseIn(
    ECHO[sensor],
    HIGH,
    25000UL
  );

  // Si no existe respuesta
  if (duracion == 0) {
    return -1.0;
  }

  return duracion * 0.0343 / 2.0;
}

// ============================================
// ACTUALIZAR ESTADO DE LOS CAJONES
// ============================================

void actualizarCajon(byte sensor) {

  distancia[sensor] = medirDistancia(sensor);

  // Comprobar lectura valida
  if (distancia[sensor] < 2.0 ||
      distancia[sensor] > 400.0) {

    estado[sensor] = DESCONOCIDO;
    candidato[sensor] = DESCONOCIDO;
    confirmaciones[sensor] = 0;

    return;
  }

  EstadoCajon nuevoEstado = estado[sensor];

  // Detectar cajon ocupado
  if (distancia[sensor] <= DIST_OCUPADO) {

    nuevoEstado = OCUPADO;

  }

  // Detectar cajon libre
  else if (distancia[sensor] >= DIST_LIBRE) {

    nuevoEstado = LIBRE;
  }

  // Confirmar dos lecturas consecutivas
  if (nuevoEstado == candidato[sensor]) {

    if (confirmaciones[sensor] < 2) {
      confirmaciones[sensor]++;
    }

  } else {

    candidato[sensor] = nuevoEstado;
    confirmaciones[sensor] = 1;
  }

  if (confirmaciones[sensor] >= 2) {

    estado[sensor] = nuevoEstado;
  }
}

// ============================================
// CONTAR ESPACIOS DISPONIBLES
// ============================================

void contarCajones() {

  cuposLibres = 0;
  cuposOcupados = 0;
  cuposDesconocidos = 0;

  for (byte i = 0; i < NUM_CAJONES; i++) {

    if (estado[i] == LIBRE) {

      cuposLibres++;

    } else if (estado[i] == OCUPADO) {

      cuposOcupados++;

    } else {

      cuposDesconocidos++;
    }
  }
}

// ============================================
// CONTROL DE PUERTA DE ENTRADA
// ============================================

void controlarEntrada() {

  // Detectar vehiculo en la entrada
  if (detectarEntrada) {

    // Abrir solo si hay cupos disponibles
    if (!entradaAbierta && cuposLibres > 0) {

      servoEntrada.write(ENTRADA_ABIERTA);

      entradaAbierta = true;

      Serial.println(F("ENTRADA AUTORIZADA"));
    }

    // Mantener abierta mientras detecte auto
    if (entradaAbierta) {

      deteccionEntrada = millis();
    }
  }

  // Cerrar despues de 2 segundos sin deteccion
  else if (entradaAbierta &&
           millis() - deteccionEntrada >= TIEMPO_ENTRADA) {

    servoEntrada.write(ENTRADA_CERRADA);

    entradaAbierta = false;

    Serial.println(F("ENTRADA CERRADA"));
  }
}

// ============================================
// CONTROL DE PUERTA DE SALIDA
// ============================================

void controlarSalida() {

  // Detectar vehiculo en la salida
  if (detectarSalida) {

    // Abrir sin importar los cupos
    if (!salidaAbierta) {

      servoSalida.write(SALIDA_ABIERTA);

      salidaAbierta = true;

      Serial.println(F("SALIDA AUTORIZADA"));
    }

    // Mantener abierta mientras detecte auto
    deteccionSalida = millis();
  }

  // Cerrar despues de 2 segundos sin deteccion
  else if (salidaAbierta &&
           millis() - deteccionSalida >= TIEMPO_SALIDA) {

    servoSalida.write(SALIDA_CERRADA);

    salidaAbierta = false;

    Serial.println(F("SALIDA CERRADA"));
  }
}

// ============================================
// ACTUALIZAR PANTALLA LCD
// ============================================

void actualizarLCD() {

  int estadoLCD;

  if (cuposLibres > 0) {

    estadoLCD = 1;

  } else if (cuposOcupados == NUM_CAJONES) {

    estadoLCD = 2;

  } else {

    estadoLCD = 3;
  }

  // Evitar parpadeos
  if (cuposLibres == ultimoCupoLCD &&
      estadoLCD == ultimoEstadoLCD) {

    return;
  }

  ultimoCupoLCD = cuposLibres;
  ultimoEstadoLCD = estadoLCD;

  // Primera linea: cantidad de cupos
  lcd.setCursor(0, 0);
  lcd.print("CUPOS LIBRES:");
  lcd.print(cuposLibres);
  lcd.print("/4");

  // Segunda linea: estado del estacionamiento
  lcd.setCursor(0, 1);

  if (estadoLCD == 1) {

    lcd.print("DISPONIBLE      ");

  } else if (estadoLCD == 2) {

    lcd.print("SIN CUPO - LLENO");

  } else {

    lcd.print("REVISAR SENSORES");
  }
}

// ============================================
// MONITOR SERIAL
// ============================================

void mostrarSerial() {

  Serial.println(F("=========================="));

  // Mostrar estado de cada cajon
  for (byte i = 0; i < NUM_CAJONES; i++) {

    Serial.print(F("Cajon "));
    Serial.print(i + 1);

    Serial.print(F(" | Distancia: "));
    Serial.print(distancia[i], 1);
    Serial.print(F(" cm | "));

    if (estado[i] == OCUPADO) {

      Serial.println(F("OCUPADO"));

    } else if (estado[i] == LIBRE) {

      Serial.println(F("LIBRE"));

    } else {

      Serial.println(F("SIN LECTURA"));
    }
  }

  Serial.print(F("Cupos libres: "));
  Serial.println(cuposLibres);

  Serial.print(F("Cupos ocupados: "));
  Serial.println(cuposOcupados);

  Serial.print(F("Cupos desconocidos: "));
  Serial.println(cuposDesconocidos);

  // Mostrar sensores infrarrojos

  Serial.print(F("IR entrada: "));
  Serial.println(
    detectarEntrada ? "DETECTADO" : "SIN VEHICULO"
  );

  Serial.print(F("IR salida: "));
  Serial.println(
    detectarSalida ? "DETECTADO" : "SIN VEHICULO"
  );

  // Mostrar estado de servomotores

  Serial.print(F("Puerta entrada: "));
  Serial.println(
    entradaAbierta ? "ABIERTA" : "CERRADA"
  );

  Serial.print(F("Puerta salida: "));
  Serial.println(
    salidaAbierta ? "ABIERTA" : "CERRADA"
  );

  // Mostrar disponibilidad

  if (cuposOcupados == NUM_CAJONES) {

    Serial.println(F("ESTACIONAMIENTO LLENO"));

  } else if (cuposLibres > 0) {

    Serial.println(F("ACCESO DISPONIBLE"));

  } else {

    Serial.println(F("REVISAR SENSORES"));
  }

  Serial.println(F("=========================="));
}