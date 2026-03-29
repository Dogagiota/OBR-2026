#include <Wire.h>
#include "Adafruit_TCS34725.h"

#define PCA_ADDR 0x70

// ===== PINOS MOTOR (PONTE H L298N) =====
// PWM deve ser feito nos pinos IN pois os EN estão ligados no 3.3V
const int IN1 = 9;  // Motor Direito Frente
const int IN2 = 8;  // Motor Direito Trás
const int IN3 = 10; // Motor Esquerdo Frente
const int IN4 = 11; // Motor Esquerdo Trás

// ===== CONFIGURAÇÕES PID =====
float Kp = 50.0;  // Aumentado significativamente para curvas rápidas
float Ki = 0.0;  
float Kd = 30.0;  // Aumentado para compensar o Kp alto

int velocidadeBase = 200; // Mais rápido conforme pedido
int maxPWM = 255;
int minPWM = 80;  // Permite reduções maiores para curvas fechadas

float erroAnterior = 0;
float integral = 0;

// ===== SENSORES TCS34725 =====
Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_2_4MS, // Ultra rápido (mínimo possível)
  TCS34725_GAIN_60X              // Ganho máximo para compensar a velocidade
);

uint16_t vBranco[4]; // Valores lidos no branco
uint16_t vPreto[4];  // Valores lidos no preto
uint16_t limiar[4];  // Ponto médio calculado
bool sensorOK[4];

void selectChannel(uint8_t canal) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(1 << canal);
  Wire.endTransmission();
}

uint16_t rawR[4], rawG[4], rawB[4], rawC[4];

// Função de leitura ultra-rápida via I2C direto (pula o delay(3) da Adafruit)
uint16_t lerRegistrador16(uint8_t canal, uint8_t reg) {
  selectChannel(canal);
  Wire.beginTransmission(0x29);
  Wire.write(0xA0 | reg); // Auto-increment para ler Low e High
  if (Wire.endTransmission() != 0) return 0;
  
  Wire.requestFrom((uint8_t)0x29, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  uint16_t low = Wire.read();
  uint16_t high = Wire.read();
  return (high << 8) | low;
}

void lerSensoresC() {
  for (int i = 0; i < 4; i++) {
    if (sensorOK[i]) {
      rawC[i] = lerRegistrador16(i, 0x14); // 0x14 = CDATAL
    } else {
      rawC[i] = 0;
    }
  }
}

void lerSensoresRGB() {
  for (int i = 0; i < 4; i++) {
    if (sensorOK[i]) {
      // Lendo R, G, B de uma vez (Registradores 0x16, 0x18, 0x1A)
      rawR[i] = lerRegistrador16(i, 0x16);
      rawG[i] = lerRegistrador16(i, 0x18);
      rawB[i] = lerRegistrador16(i, 0x1A);
    }
  }
}

uint32_t getSumRGB(int i) {
  return (uint32_t)rawR[i] + rawG[i] + rawB[i];
}

void calibrar() {
  Serial.println("Calibrando... Passe os sensores sobre o BRANCO agora.");
  delay(2000);
  lerSensoresC();
  for (int i = 0; i < 4; i++) vBranco[i] = rawC[i];
  
  Serial.println("Calibrando... Passe os sensores sobre o PRETO agora.");
  delay(3000);
  lerSensoresC();
  for (int i = 0; i < 4; i++) vPreto[i] = rawC[i];

  for (int i = 0; i < 4; i++) {
    // Calculamos o limiar tendendo ao branco (70% branco + 30% preto)
    // Isso torna a detecção de "meio-termo" mais sensível ao preto
    limiar[i] = (vBranco[i] * 7 + vPreto[i] * 3) / 10;
    Serial.print("Sensor "); Serial.print(i);
    Serial.print(" | B: "); Serial.print(vBranco[i]);
    Serial.print(" | P: "); Serial.print(vPreto[i]);
    Serial.print(" | Limiar: "); Serial.println(limiar[i]);
  }
  Serial.println("Calibração concluída!");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000); // barramento I2C a 400kHz (mais rápido)

  for (int i = 0; i < 4; i++) {
    selectChannel(i);
    sensorOK[i] = tcs.begin();
    if (!sensorOK[i]) {
      Serial.print("Erro no sensor "); Serial.println(i);
    }
    delay(50);
  }

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(13, OUTPUT); // LED Interno para sinalização

  calibrar();
}

// ===== CONTROLE DE MOTORES =====

void moverMotores(int vEsq, int vDir) {
  // Motor Esquerdo
  if (vEsq > 0) {
    analogWrite(IN3, constrain(vEsq, minPWM, maxPWM));
    digitalWrite(IN4, LOW);
  } else if (vEsq < 0) {
    digitalWrite(IN3, LOW);
    analogWrite(IN4, constrain(abs(vEsq), minPWM, maxPWM));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }

  // Motor Direito
  if (vDir > 0) {
    analogWrite(IN1, constrain(vDir, minPWM, maxPWM));
    digitalWrite(IN2, LOW);
  } else if (vDir < 0) {
    digitalWrite(IN1, LOW);
    analogWrite(IN2, constrain(abs(vDir), minPWM, maxPWM));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
}

void loop() {
  lerSensoresC();   // Leitura rápida (Clear) para o PID
  lerSensoresRGB(); // Leitura das cores (RGB) para debug e curvas
  bool s[4];
  int somaSensores = 0;
  float erro = 0;

  for (int i = 0; i < 4; i++) {
    // Novo critério: R <= 300, G <= 300 e B <= 250
    s[i] = (rawR[i] <= 300 && rawG[i] <= 300 && rawB[i] <= 250);
    if (s[i]) somaSensores++;
  }

  // ===== LÓGICA DE CURVAS BRUSCAS E INTERSEÇÕES =====
  
  // Se os dois da direita pegarem (ou só o extremo direito)
  if (s[3] && s[2]) {
     moverMotores(220, -180); // Giro Tank para Direita
     return;
  }
  // Se os dois da esquerda pegarem (ou só o extremo esquerdo)
  else if (s[0] && s[1]) {
     moverMotores(-180, 220); // Giro Tank para Esquerda
     return;
  }
  // Caso especial: linha no extremo esquerdo (perda iminente)
  else if (s[0]) {
     moverMotores(-180, 180);
     return;
  }
  // Caso especial: linha no extremo direito (perda iminente)
  else if (s[3]) {
     moverMotores(180, -180);
     return;
  }
  // Interseção completa (todos pretos ou meio pretos)
  else if (s[1] && s[2]) {
     // Apenas segue reto ou trata como PID normal
     // (Podemos adicionar detecção de verde aqui futuramente)
  }

  // Debug dos sensores (Mostra RGB)
  for (int i = 0; i < 4; i++) {
    Serial.print("S"); Serial.print(i); Serial.print(":");
    Serial.print(" R:"); Serial.print(rawR[i]);
    Serial.print(" G:"); Serial.print(rawG[i]);
    Serial.print(" B:"); Serial.print(rawB[i]);
    Serial.print(s[i] ? " [B] " : " [W] ");
  }
  Serial.print("| Erro:"); Serial.println(erro);

  // PID TRADICIONAL
  if (somaSensores > 0) {
    // Cálculo do erro (Pesos aumentados para os do meio serem mais "brutos")
    erro = (s[0] * -4.0 + s[1] * -2.0 + s[2] * 2.0 + s[3] * 4.0) / somaSensores;
  } else {
    // Se perdeu a linha, sustenta o último erro para girar e achar
    if (abs(erroAnterior) > 0.1) {
       erro = (erroAnterior > 0) ? 4.0 : -4.0;
    } else {
       erro = 0;
    }
  }

  // PID
  float P = erro * Kp;
  integral += erro;
  float I = integral * Ki;
  float D = (erro - erroAnterior) * Kd;
  float correcao = P + I + D;

  int vEsq = velocidadeBase + correcao;
  int vDir = velocidadeBase - correcao;

  // Lógica Especial: Curvas de 90 graus (OBR)
  // Se s0 detecta e o robô está muito fora, força giro
  if (s[0] && !s[2] && !s[3]) { // Só extremo esquerdo
    moverMotores(-180, 210); // Giro brusco acelerado para esquerda
  } 
  else if (s[3] && !s[0] && !s[1]) { // Só extremo direito
    moverMotores(210, -180); // Giro brusco acelerado para direita
  }
  else {
    moverMotores(vEsq, vDir);
  }

  erroAnterior = erro;
}