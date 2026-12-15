#include <Servo.h>

// ============================================================================
// PINAGEM PWM DOS 5 SERVOMOTORES (Ordem: Polegar, Indicador, Médio, Anelar, Mindinho)
// ============================================================================
const uint8_t PINOS_SERVOS[5] = {3, 5, 6, 9, 10};

// Posição segura inicial (mão aberta) — deve coincidir com 'aberto' no Python
const int ANGULO_INICIAL[5] = {10, 10, 10, 10, 10};

const unsigned long BAUD_RATE = 115200;
const uint8_t TAM_BUFFER = 32;

Servo servos[5];
char bufferSerial[TAM_BUFFER];
uint8_t idxBuffer = 0;
bool recebendoPacote = false;

void aplicarAngulos(const int angulos[5]) {
  for (uint8_t i = 0; i < 5; i++) {
    int seguro = constrain(angulos[i], 0, 180);
    servos[i].write(seguro);
  }
}

void processarPacote(const char* dados) {
  int ang[5];
  // Espera exatamente 5 inteiros separados por vírgula: "p,i,m,a,mi"
  if (sscanf(dados, "%d,%d,%d,%d,%d", &ang[0], &ang[1], &ang[2], &ang[3], &ang[4]) == 5) {
    aplicarAngulos(ang);
  }
}

void setup() {
  Serial.begin(BAUD_RATE);

  for (uint8_t i = 0; i < 5; i++) {
    servos[i].attach(PINOS_SERVOS[i]);
  }

  // Inicializa todos os dedos abertos para não tensionar os tendões no boot
  aplicarAngulos(ANGULO_INICIAL);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '<') {
      recebendoPacote = true;
      idxBuffer = 0;
    } else if (c == '>' && recebendoPacote) {
      bufferSerial[idxBuffer] = '\0';
      processarPacote(bufferSerial);
      recebendoPacote = false;
      idxBuffer = 0;
    } else if (recebendoPacote) {
      if (idxBuffer < TAM_BUFFER - 1) {
        bufferSerial[idxBuffer++] = c;
      } else {
        // Descarta pacote corrompido caso exceda o tamanho esperado
        recebendoPacote = false;
        idxBuffer = 0;
      }
    }
  }
}