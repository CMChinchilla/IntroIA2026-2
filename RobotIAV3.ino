// =========================================================
// BLOQUE 1: CONFIGURACIÓN (PISTA 70x60cm), GRAFO Y MOTORES
// =========================================================

// --- PINES SENSORES TCRT5000 (DO: 0 = Blanco, 1 = Negro/Pared) ---
const int sensorIzq = 33;
const int sensorCen = 32;
const int sensorDer = 35;

// --- PINES PUENTE H L298N ---
const int ENA = 13; // PWM Motor Izquierdo
const int IN1 = 12;
const int IN2 = 14;
const int IN3 = 27;
const int IN4 = 26;
const int ENB = 25; // PWM Motor Derecho

// --- VELOCIDADES CALIBRADAS (MOTORES 12V + 2x18650) ---
int velAvance      = 210;  // Velocidad crucero en pasillo blanco
int velCorreccion  = 125;  // Velocidad rueda interna al rozar pared
int velRetroceso   = 210;  // Velocidad para retroceder al topar frente
int velGiro        = 230;  // Velocidad de giro sobre su eje

// --- TIEMPOS CALIBRABLES PARA PISTA 70x60 cm ---
int tiempoAtras    = 200;  // ms retroceso para separar nariz de pared frontal
int tiempoGiro     = 520;  // ms para girar 90 grados exactos
int tiempoPasoMs   = 1350; // ms que tarda el robot en avanzar ~1 celda (15 cm)
int tiempoVistazo  = 190;  // ms de giro rápido para mirar si hay cruce en "T"
int toleranciaNodo = 650;  // Margen en ms para reconocer un nodo ya visitado
int tiempoSalidaMs = 5200; // ms continuos en blanco para confirmar salida exterior

// --- DIRECCIONES CARDINALES GLOBALES ---
const uint8_t NORTE = 0;
const uint8_t ESTE  = 1;
const uint8_t SUR   = 2;
const uint8_t OESTE = 3;

// --- CONSTANTES DEL GRAFO ---
const int8_t  MAX_NODOS    = 40;
const int8_t  SIN_CAMINO   = -2;
const int8_t  SIN_EXPLORAR = -1;

struct Nodo {
  int8_t   vecino[4];
  uint16_t pesoMs[4];
  int32_t  estX;
  int32_t  estY;
  bool     visitado;
};

Nodo     grafo[MAX_NODOS];
int8_t   totalNodos       = 0;
int8_t   nodoActual       = 0;
int8_t   nodoMeta         = -1;
uint8_t  orientacion      = NORTE;
bool     mapeoActivo      = true;
bool     salioLaberinto   = false;

// --- UTILIDADES DE ORIENTACIÓN ---
uint8_t dirOpuesta(uint8_t dir)   { return (dir + 2) % 4; }
uint8_t dirDerecha(uint8_t dir)   { return (dir + 1) % 4; }
uint8_t dirIzquierda(uint8_t dir) { return (dir + 3) % 4; }

const char* nombreDir(uint8_t dir) {
  const char* nombres[4] = {"N", "E", "S", "O"};
  return nombres[dir % 4];
}

void calcularCoordenadaEstimada(int8_t idOrigen, uint8_t dir, uint32_t tiempoMs,
                                int32_t &nuevoX, int32_t &nuevoY) {
  nuevoX = grafo[idOrigen].estX;
  nuevoY = grafo[idOrigen].estY;

  if      (dir == NORTE) nuevoY += (int32_t)tiempoMs;
  else if (dir == SUR)   nuevoY -= (int32_t)tiempoMs;
  else if (dir == ESTE)  nuevoX += (int32_t)tiempoMs;
  else if (dir == OESTE) nuevoX -= (int32_t)tiempoMs;
}

// --- GESTIÓN DEL GRAFO ---
int8_t crearNodo(int32_t x, int32_t y) {
  if (totalNodos >= MAX_NODOS) return -1;
  int8_t id = totalNodos++;
  for (uint8_t d = 0; d < 4; d++) {
    grafo[id].vecino[d] = SIN_CAMINO;
    grafo[id].pesoMs[d] = 0;
  }
  grafo[id].estX     = x;
  grafo[id].estY     = y;
  grafo[id].visitado = false;
  return id;
}

void registrarSalidaAbierta(int8_t idNodo, uint8_t dirGlobal) {
  if (idNodo < 0 || idNodo >= totalNodos) return;
  if (grafo[idNodo].vecino[dirGlobal] == SIN_CAMINO) {
    grafo[idNodo].vecino[dirGlobal] = SIN_EXPLORAR;
  }
}

void conectarNodos(int8_t idOrigen, uint8_t dirSalida, int8_t idDestino, uint16_t tiempoMs) {
  if (idOrigen < 0 || idDestino < 0) return;
  uint8_t dirEntrada = dirOpuesta(dirSalida);

  grafo[idOrigen].vecino[dirSalida]   = idDestino;
  grafo[idOrigen].pesoMs[dirSalida]   = tiempoMs;

  grafo[idDestino].vecino[dirEntrada] = idOrigen;
  grafo[idDestino].pesoMs[dirEntrada] = tiempoMs;
}

int8_t buscarNodoCercano(int32_t x, int32_t y, int32_t tolerancia) {
  for (int8_t i = 0; i < totalNodos; i++) {
    if (abs(grafo[i].estX - x) <= tolerancia &&
        abs(grafo[i].estY - y) <= tolerancia) {
      return i;
    }
  }
  return -1;
}

bool quedanFronteras() {
  for (int8_t i = 0; i < totalNodos; i++) {
    for (uint8_t d = 0; d < 4; d++) {
      if (grafo[i].vecino[d] == SIN_EXPLORAR) return true;
    }
  }
  return false;
}

void imprimirMapaSerial() {
  Serial.println("\n========= MAPA ACTUALIZADO =========");
  Serial.printf("Nodos: %d | Actual: N%d | Orientacion: %s\n",
                totalNodos, nodoActual, nombreDir(orientacion));
  for (int8_t i = 0; i < totalNodos; i++) {
    Serial.printf("N%02d (%ld, %ld): ", i, grafo[i].estX, grafo[i].estY);
    for (uint8_t d = 0; d < 4; d++) {
      Serial.printf("%s=", nombreDir(d));
      if (grafo[i].vecino[d] == SIN_CAMINO)        Serial.print("X ");
      else if (grafo[i].vecino[d] == SIN_EXPLORAR) Serial.print("? ");
      else Serial.printf("N%d(%ums) ", grafo[i].vecino[d], grafo[i].pesoMs[d]);
    }
    Serial.println();
  }
  Serial.println("====================================");
}

// --- CONTROL DE MOTORES CON FRENO ACTIVO ---
void moverMotores(int velIzq, int velDer) {
  if (velIzq > 0) {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    analogWrite(ENA, velIzq);
  } else if (velIzq < 0) {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    analogWrite(ENA, -velIzq);
  } else {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
    analogWrite(ENA, 255);
  }

  if (velDer > 0) {
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    analogWrite(ENB, velDer);
  } else if (velDer < 0) {
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
    analogWrite(ENB, -velDer);
  } else {
    digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
    analogWrite(ENB, 255);
  }
}

void detener(uint16_t pausaMs = 80) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(35);

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  delay(pausaMs);
}

void girarHacia(uint8_t dirObjetivo) {
  uint8_t diff = (dirObjetivo - orientacion + 4) % 4;
  if (diff == 0) return;

  if (diff == 1) {        // 90° Derecha
    moverMotores(velGiro, -velGiro);
    delay(tiempoGiro);
  } else if (diff == 3) { // 90° Izquierda
    moverMotores(-velGiro, velGiro);
    delay(tiempoGiro);
  } else if (diff == 2) { // 180° Media vuelta
    moverMotores(velGiro, -velGiro);
    delay(tiempoGiro * 2);
  }

  detener(80);
  orientacion = dirObjetivo;
}
// =========================================================
// BLOQUE 2: NAVEGACIÓN POR CELDAS (CRUCES EN T) Y DIJKSTRA
// =========================================================

// Hace un vistazo rápido de ~35° (tiempoVistazo) hacia un lado (-1 Izq, +1 Der).
// Si hay pared lateral cercana, el sensor exterior pisa la línea negra de inmediato.
// Si sigue viendo blanco tras el vistazo, hay un cruce abierto en "T".
bool vistazoLateral(int sentido) {
  uint32_t inicio = millis();
  bool hayPared = false;

  if (sentido < 0) moverMotores(-velGiro, velGiro);
  else             moverMotores(velGiro, -velGiro);

  while (millis() - inicio < (uint32_t)tiempoVistazo) {
    if (digitalRead(sensorIzq) == 1 ||
        digitalRead(sensorCen) == 1 ||
        digitalRead(sensorDer) == 1) {
      hayPared = true;
      break;
    }
    delay(5);
  }

  uint32_t girado = millis() - inicio;
  detener(50);

  if (girado > 25) {
    uint32_t retorno = (girado > 15) ? (girado - 12) : girado;
    if (sentido < 0) moverMotores(velGiro, -velGiro);
    else             moverMotores(-velGiro, velGiro);
    delay(retorno);
    detener(50);
  }

  return !hayPared;
}

// Avanza celda por celda hasta encontrar:
// 1. Una pared frontal (paredFrente = true)
// 2. Una bifurcación abierta en "T" (libreIzq o libreDer = true)
// 3. La salida exterior (salioLaberinto = true)
uint32_t avanzarHastaEvento(bool &paredFrente, bool &libreIzq, bool &libreDer) {
  uint32_t tiempoTotalCorredor = 0;
  paredFrente    = false;
  libreIzq       = false;
  libreDer       = false;
  salioLaberinto = false;

  while (true) {
    uint32_t inicioPaso = millis();
    bool topeEnEstePaso = false;

    // Avanzar un paso equivalente a 1 celda (~tiempoPasoMs)
    while (millis() - inicioPaso < (uint32_t)tiempoPasoMs) {
      uint32_t acumuladoActual = tiempoTotalCorredor + (millis() - inicioPaso);

      // Verificar si superó el largo máximo de pasillo (salió al exterior abierto)
      if (acumuladoActual >= (uint32_t)tiempoSalidaMs) {
        detener(80);
        salioLaberinto = true;
        libreIzq = true;
        libreDer = true;
        return acumuladoActual;
      }

      int izq = digitalRead(sensorIzq);
      int cen = digitalRead(sensorCen);
      int der = digitalRead(sensorDer);

      // Impacto frontal contra pared negra
      if (cen == 1 || (izq == 1 && der == 1)) {
        delay(15);
        if (digitalRead(sensorCen) == 1 ||
           (digitalRead(sensorIzq) == 1 && digitalRead(sensorDer) == 1)) {
          tiempoTotalCorredor += (millis() - inicioPaso);
          detener(60);

          moverMotores(-velRetroceso, -velRetroceso);
          delay(tiempoAtras);
          detener(80);

          paredFrente = true;
          topeEnEstePaso = true;
          break;
        }
      }
      // Corrección suave dentro del pasillo
      else if (izq == 1 && der == 0) {
        moverMotores(velAvance, velCorreccion);
      }
      else if (izq == 0 && der == 1) {
        moverMotores(velCorreccion, velAvance);
      }
      else {
        moverMotores(velAvance, velAvance);
      }

      delay(5);
    }

    if (!topeEnEstePaso) {
      tiempoTotalCorredor += tiempoPasoMs;
      detener(60);
    }

    // Sondear aperturas laterales mediante vistazo rápido (sin perder orientación)
    libreIzq = vistazoLateral(-1);
    libreDer = vistazoLateral(+1);

    // Si hay pared al frente O se abrió un pasillo lateral (cruce en T), detener avance
    if (paredFrente || libreIzq || libreDer) {
      return tiempoTotalCorredor;
    }
  }
}

// --- ALGORITMO DE DIJKSTRA ---
int8_t calcularRutaDijkstra(int8_t origen, int8_t destino, int8_t ruta[]) {
  if (origen < 0 || destino < 0 || origen >= totalNodos || destino >= totalNodos) {
    return 0;
  }

  uint32_t dist[MAX_NODOS];
  int8_t   previo[MAX_NODOS];
  bool     procesado[MAX_NODOS];

  for (int8_t i = 0; i < totalNodos; i++) {
    dist[i]      = 0xFFFFFFFF;
    previo[i]    = -1;
    procesado[i] = false;
  }

  dist[origen] = 0;

  for (int8_t count = 0; count < totalNodos; count++) {
    int8_t u = -1;
    uint32_t minDist = 0xFFFFFFFF;

    for (int8_t i = 0; i < totalNodos; i++) {
      if (!procesado[i] && dist[i] < minDist) {
        minDist = dist[i];
        u = i;
      }
    }

    if (u == -1 || u == destino) break;
    procesado[u] = true;

    for (uint8_t d = 0; d < 4; d++) {
      int8_t v = grafo[u].vecino[d];
      if (v >= 0 && !procesado[v]) {
        uint32_t nuevaDist = dist[u] + grafo[u].pesoMs[d];
        if (nuevaDist < dist[v]) {
          dist[v]   = nuevaDist;
          previo[v] = u;
        }
      }
    }
  }

  if (dist[destino] == 0xFFFFFFFF) return 0;

  int8_t tempRuta[MAX_NODOS];
  int8_t pasos = 0;
  int8_t actual = destino;

  while (actual != -1 && pasos < MAX_NODOS) {
    tempRuta[pasos++] = actual;
    actual = previo[actual];
  }

  for (int8_t i = 0; i < pasos; i++) {
    ruta[i] = tempRuta[pasos - 1 - i];
  }

  return pasos;
}

int8_t obtenerDireccionEntreNodos(int8_t nodoA, int8_t nodoB) {
  for (uint8_t d = 0; d < 4; d++) {
    if (grafo[nodoA].vecino[d] == nodoB) return d;
  }
  return -1;
}

void ejecutarRutaOptima(int8_t origen, int8_t destino) {
  int8_t ruta[MAX_NODOS];
  int8_t totalPasos = calcularRutaDijkstra(origen, destino, ruta);

  if (totalPasos <= 1) {
    Serial.println("No se encontro ruta valida o ya estas en el destino.");
    return;
  }

  Serial.print("Ejecutando ruta optima: ");
  for (int8_t i = 0; i < totalPasos; i++) {
    Serial.printf("N%d ", ruta[i]);
  }
  Serial.println();

  for (int8_t i = 0; i < totalPasos - 1; i++) {
    int8_t dirSiguiente = obtenerDireccionEntreNodos(ruta[i], ruta[i + 1]);
    if (dirSiguiente == -1) break;

    girarHacia((uint8_t)dirSiguiente);

    // Avanzar el tiempo exacto registrado para esa arista o hasta topar pared
    uint16_t tiempoTramo = grafo[ruta[i]].pesoMs[dirSiguiente];
    uint32_t inicio = millis();

    while (millis() - inicio < tiempoTramo) {
      int izq = digitalRead(sensorIzq);
      int cen = digitalRead(sensorCen);
      int der = digitalRead(sensorDer);

      if (cen == 1 || (izq == 1 && der == 1)) {
        detener(50);
        moverMotores(-velRetroceso, -velRetroceso);
        delay(tiempoAtras);
        detener(60);
        break;
      } else if (izq == 1 && der == 0) {
        moverMotores(velAvance, velCorreccion);
      } else if (izq == 0 && der == 1) {
        moverMotores(velCorreccion, velAvance);
      } else {
        moverMotores(velAvance, velAvance);
      }
      delay(5);
    }

    detener(70);
    nodoActual = ruta[i + 1];
  }

  Serial.println("¡Destino alcanzado por la ruta mas corta!");
}
// =========================================================
// BLOQUE 3: EXPLORACIÓN, SETUP Y LOOP PRINCIPAL
// =========================================================

uint8_t elegirSiguienteDireccion(int8_t idNodo) {
  uint8_t prioridades[3] = {
    dirIzquierda(orientacion),
    orientacion,
    dirDerecha(orientacion)
  };

  // 1. Priorizar salidas SIN_EXPLORAR
  for (uint8_t i = 0; i < 3; i++) {
    if (grafo[idNodo].vecino[prioridades[i]] == SIN_EXPLORAR) return prioridades[i];
  }
  // 2. Retroceder por caminos ya conectados si no hay fronteras locales
  for (uint8_t i = 0; i < 3; i++) {
    if (grafo[idNodo].vecino[prioridades[i]] >= 0) return prioridades[i];
  }
  // 3. Callejón sin salida
  return dirOpuesta(orientacion);
}

void setup() {
  Serial.begin(115200);

  pinMode(sensorIzq, INPUT);
  pinMode(sensorCen, INPUT);
  pinMode(sensorDer, INPUT);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);

  detener(2000); // Pausa de 2 segundos tras encender

  totalNodos  = 0;
  orientacion = NORTE;
  nodoActual  = crearNodo(0, 0);
  grafo[nodoActual].visitado = true;

  bool libreIzq = vistazoLateral(-1);
  bool libreDer = vistazoLateral(+1);
  bool libreFre = (digitalRead(sensorCen) == 0);

  if (libreFre) registrarSalidaAbierta(nodoActual, orientacion);
  if (libreIzq) registrarSalidaAbierta(nodoActual, dirIzquierda(orientacion));
  if (libreDer) registrarSalidaAbierta(nodoActual, dirDerecha(orientacion));

  imprimirMapaSerial();

  if (quedanFronteras()) {
    girarHacia(elegirSiguienteDireccion(nodoActual));
  }
}

void loop() {
  if (!mapeoActivo) {
    detener(100);
    return;
  }

  // 1. Avanzar por el pasillo hasta topar pared, detectar cruce en T o salir
  bool paredFrente = false;
  bool libreIzq    = false;
  bool libreDer    = false;
  uint32_t msCorredor = avanzarHastaEvento(paredFrente, libreIzq, libreDer);

  // 2. Calcular coordenada estimada y buscar si el nodo ya existe (ciclos)
  int32_t estX, estY;
  calcularCoordenadaEstimada(nodoActual, orientacion, msCorredor, estX, estY);

  int8_t idDestino = buscarNodoCercano(estX, estY, toleranciaNodo);
  if (idDestino == -1) {
    idDestino = crearNodo(estX, estY);
    if (idDestino == -1) {
      mapeoActivo = false;
      return;
    }
  }

  uint16_t pesoFinal = (msCorredor > 65535) ? 65535 : (uint16_t)msCorredor;
  conectarNodos(nodoActual, orientacion, idDestino, pesoFinal);

  nodoActual = idDestino;
  grafo[nodoActual].visitado = true;

  // 3. Evaluar si llegó a la salida exterior o registrar nuevas fronteras
  if (salioLaberinto) {
    nodoMeta = nodoActual;
    Serial.printf("¡META DETECTADA EN N%d (Salida exterior)!\n", nodoMeta);
  } else {
    if (!paredFrente) registrarSalidaAbierta(nodoActual, orientacion);
    if (libreIzq)     registrarSalidaAbierta(nodoActual, dirIzquierda(orientacion));
    if (libreDer)     registrarSalidaAbierta(nodoActual, dirDerecha(orientacion));
  }

  imprimirMapaSerial();

  // 4. Si ya exploró todo el laberinto, ejecutar Dijkstra hacia la meta
  if (!quedanFronteras()) {
    Serial.println("Mapeo completado. Calculando ruta optima con Dijkstra...");
    detener(1500);

    int8_t objetivo = (nodoMeta != -1) ? nodoMeta : 0;
    ejecutarRutaOptima(nodoActual, objetivo);

    mapeoActivo = false;
    return;
  }

  // 5. Elegir siguiente dirección y continuar exploración
  uint8_t sigDir = elegirSiguienteDireccion(nodoActual);
  girarHacia(sigDir);
}
