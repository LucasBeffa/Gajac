/**
 * @file Master.cpp
 * @author Lucas Jácomo Beffa (lucasjacomob@gmail.com)
 * @brief Robô Comando via ESP-NOW - Protocolo binário (1 byte por comando)
 * @version 2.0
 * @date 08-12-2026
 * Versão da Placa: FireBeetle 2 ESP32-E
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include <math.h>
#include <esp_wifi.h>


// ============ HARDWARE ============
#define I2C_SDA   5
#define I2C_SCL   4
#define MPU_ADDR  0x68

// ============ ZONA MORTA (PARADO) ============
const int LIMITA = 3000;

// ============ HISTERESE (graus) ============
const float HISTERESE = 5.0;

// ============ CALIBRAÇÃO (aplicada no setup) ============
const int AcXcal = -950;
const int AcYcal = -300;
const int AcZcal = 0;
const int tcal   = -1600;
const int GyXcal = 480;
const int GyYcal = 170;
const int GyZcal = 210;

// ============ MAC DO ROBÔ ============
uint8_t slave[] = {0x6C, 0xC8, 0x40, 0x88, 0x2A, 0xE0};

// ============ COMANDOS ============
// Setor 0 = DIREITA (centro 0°) até setor 7 = SUDESTE (centro 315°)
enum Comando : uint8_t {
    CMD_DIREITA   = 0,
    CMD_NORDESTE  = 1,
    CMD_FRENTE    = 2,
    CMD_NOROESTE  = 3,
    CMD_ESQUERDA  = 4,
    CMD_SUDOESTE  = 5,
    CMD_RE        = 6,
    CMD_SUDESTE   = 7,
    CMD_PARADO    = 8
};

const char* nomeComando(uint8_t cmd) {
    switch (cmd) {
        case CMD_DIREITA:  return "DIREITA";
        case CMD_NORDESTE: return "NORDESTE";
        case CMD_FRENTE:   return "FRENTE";
        case CMD_NOROESTE: return "NOROESTE";
        case CMD_ESQUERDA: return "ESQUERDA";
        case CMD_SUDOESTE: return "SUDOESTE";
        case CMD_RE:       return "RE";
        case CMD_SUDESTE:  return "SUDESTE";
        case CMD_PARADO:   return "PARADO";
        default:           return "?";
    }
}

// ============ ESTADO GLOBAL ============
int16_t AcX, AcY, AcZ, Tmp, GyX, GyY, GyZ;
int AcXf, AcYf;
double pitch, roll, temperatura;
int setorAtual = -1;              // -1 = ainda não definido
uint8_t pacote[1];
uint8_t ultimoComandoEnviado = 0xFF;

// ============ PROTÓTIPOS ============
void  getAngle(int Ax, int Ay, int Az);
float calcularAngulo(int x, int y);
int   getSetor(float angulo);
bool  isDeepInside(float angulo, int setor);

// ============ SETUP ============
void setup() {
    Serial.begin(115200);
    delay(200);

    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);
    Wire.write(0);
    Wire.endTransmission(true);

    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);  // força canal 1

    if (esp_now_init() != ESP_OK) {
        Serial.println("Erro ao iniciar ESP-NOW");
        return;
    }

    esp_now_peer_info_t slaveInfo;
    memset(&slaveInfo, 0, sizeof(slaveInfo));
    memcpy(slaveInfo.peer_addr, slave, 6);
    slaveInfo.channel = 0;
    slaveInfo.encrypt = false;
    slaveInfo.ifidx   = WIFI_IF_STA;

    if (esp_now_add_peer(&slaveInfo) != ESP_OK) {
        Serial.println("Falha ao adicionar peer");
        return;
    }

    Serial.print("Luva pronta. MAC local: ");
    Serial.println(WiFi.macAddress());
}

// ============ LOOP ============
void loop() {
    // ---------- Leitura do MPU ----------
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);

    if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, true) != 14) {
        Serial.println("Falha I2C");
        delay(50);
        return;
    }

    AcX = Wire.read() << 8 | Wire.read();
    AcY = Wire.read() << 8 | Wire.read();
    AcZ = Wire.read() << 8 | Wire.read();
    Tmp = Wire.read() << 8 | Wire.read();
    GyX = Wire.read() << 8 | Wire.read();
    GyY = Wire.read() << 8 | Wire.read();
    GyZ = Wire.read() << 8 | Wire.read();

    AcXf = AcX + AcXcal;
    AcYf = AcY + AcYcal;

    getAngle(AcXf, AcYf, AcZ);

    // ---------- Classificação ----------
    uint8_t comando;

    if (abs(AcXf) < LIMITA && abs(AcYf) < LIMITA) {
        // Zona morta: luva praticamente nivelada
        comando = CMD_PARADO;
        setorAtual = -1;    // reset da histerese
    } else {
        float angulo  = calcularAngulo(AcXf, AcYf);
        int  candidato = getSetor(angulo);

        if (setorAtual < 0) {
            // Primeira classificação após sair de PARADO
            setorAtual = candidato;
        } else if (candidato != setorAtual && isDeepInside(angulo, candidato)) {
            // Só troca de setor se estiver bem dentro do novo
            setorAtual = candidato;
        }

        comando = (uint8_t)setorAtual;
    }

    // ---------- Debug ----------
    Serial.print("Pitch: "); Serial.print(pitch, 1);
    Serial.print("  Roll: "); Serial.print(roll, 1);
    Serial.print("  Ang: ");  Serial.print(calcularAngulo(AcXf, AcYf), 1);
    Serial.print("  -> ");    Serial.println(nomeComando(comando));

    // ---------- Envio ESP-NOW ----------
    static unsigned long lastSend = 0;
    const  unsigned long intervalo = 150;

    bool mudouComando = (comando != ultimoComandoEnviado);
    bool keepAlive    = (millis() - lastSend >= intervalo);

    if (mudouComando || keepAlive) {
        pacote[0] = comando;
        esp_now_send(slave, pacote, sizeof(pacote));
        ultimoComandoEnviado = comando;
        lastSend = millis();
    }

    delay(50);   // ~20 Hz de leitura
}

// ============ FUNÇÕES AUXILIARES ============

float calcularAngulo(int x, int y) {
    float ang = atan2((float)y, (float)x) * 180.0 / PI;
    if (ang < 0) ang += 360.0;
    return ang;
}


int getSetor(float angulo) {
    int s = (int)((angulo + 22.5) / 45.0) % 8;
    if (s < 0) s += 8;
    return s;
}


bool isDeepInside(float angulo, int setor) {
    float centro = setor * 45.0;
    float diff   = fabs(angulo - centro);
    if (diff > 180.0) diff = 360.0 - diff;
    return diff < (22.5 - HISTERESE);
}

void getAngle(int Ax, int Ay, int Az) {
    pitch = atan2((double)Ax, sqrt((double)Ay * Ay + (double)Az * Az)) * 180.0 / PI;
    roll  = atan2((double)Ay, sqrt((double)Ax * Ax + (double)Az * Az)) * 180.0 / PI;
}