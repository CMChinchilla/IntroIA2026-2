// --- PINES SENSORES TCRT5000 (DO) ---
const int sensorIzq = 33;
const int sensorCen = 32;
const int sensorDer = 35;

// --- PINES PUENTE H L298N (6 pines seguidos lado izquierdo ESP32) ---
const int ENA = 13; // PWM Motor Izquierdo
const int IN1 = 12;
const int IN2 = 14;
const int IN3 = 27;
const int IN4 = 26;
const int ENB = 25; // PWM Motor Derecho

// --- AJUSTES DE VELOCIDAD Y TIEMPOS ---
int velAvance = 190;     // Velocidad de avance normal (0 - 255)
int velRetroceso = 200;  // Velocidad al retroceder
int velGiro = 210;       // Velocidad al girar en esquinas

int tiempoAtras = 280;   // Milisegundos retrocediendo antes de girar
int tiempoGiro = 450;    // Milisegundos girando (ajusta para lograr ~90 grados)

bool finalizado = false; // Bandera para detenerse al llegar al FINAL (1,1,1)

void setup() {
  Serial.begin(115200);

  pinMode(sensorIzq, INPUT);
  pinMode(sensorCen, INPUT);
  pinMode(sensorDer, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  moverMotores(0, 0);
  delay(2000); // Pausa de 2 segundos antes de arrancar al encender
}

void loop() {
  // Si ya llegó al FINAL (1,1,1), se queda detenido
  if (finalizado) {
    moverMotores(0, 0);
    return;
  }

  int izq = digitalRead(sensorIzq);
  int cen = digitalRead(sensorCen);
  int der = digitalRead(sensorDer);

  // 1. FINAL: Los 3 sensores en negro (1, 1, 1)
  if (izq == 1 && cen == 1 && der == 1) {
    // Pequeña confirmación de 30ms para evitar falsos positivos por ruido
    delay(30);
    if (digitalRead(sensorIzq) == 1 && digitalRead(sensorCen) == 1 && digitalRead(sensorDer) == 1) {
      moverMotores(0, 0);
      finalizado = true;
    }
  } 
  // 2. ESQUINA IZQUIERDA (1, 1, 0) -> Retroceder y Girar DERECHA
  else if (izq == 1 && cen == 1 && der == 0) {
    retrocederYGirarDerecha();
  } 
  // 3. ESQUINA DERECHA (0, 1, 1) -> Retroceder y Girar IZQUIERDA
  else if (izq == 0 && cen == 1 && der == 1) {
    retrocederYGirarIzquierda();
  } 
  // 4. TODOS LOS DEMÁS CASOS -> Avanzar
  else {
    moverMotores(velAvance, velAvance);
  }

  delay(5);
}

// --- MANIOBRAS ---
void retrocederYGirarDerecha() {
  moverMotores(0, 0);
  delay(80);
  moverMotores(-velRetroceso, -velRetroceso);
  delay(tiempoAtras);
  moverMotores(velGiro, -velGiro);
  delay(tiempoGiro);
}

void retrocederYGirarIzquierda() {
  moverMotores(0, 0);
  delay(80);
  moverMotores(-velRetroceso, -velRetroceso);
  delay(tiempoAtras);
  moverMotores(-velGiro, velGiro);
  delay(tiempoGiro);
}

// --- CONTROL DE MOTORES L298N ---
void moverMotores(int velIzq, int velDer) {
  // Motor Izquierdo
  if (velIzq > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, velIzq);
  } else if (velIzq < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -velIzq);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }

  // Motor Derecho
  if (velDer > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, velDer);
  } else if (velDer < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -velDer);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}
