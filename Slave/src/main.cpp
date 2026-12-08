/**
 * @file SLAVE.cpp
 * @author Lucas Jácomo Beffa (lucasjacomob@gmail.com)
 * @brief Robô receptor via ESP-NOW - Protocolo binário (1 byte por comando)
 * @version 2.0
 * @date 08-12-2026
 * Versão da Placa: FireBeetle 2 ESP32-E
 */

#include <Arduino.h>
#include <esp_wifi.h>
#include <WiFi.h>
#include <esp_now.h>

// -------------------------------------------------------- Pinos dos motores
#define m1a 16
#define m1b 17
#define m2a 5
#define m2b 18

const int pwmMotorA = 25;
const int pwmMotorB = 26;

const int freq = 20000;
const int bits = 8;

// Canais PWM
const int canalMotorA = 0;
const int canalMotorB = 1;

// -------------------------------------------------------- Protocolo de comandos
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

// -------------------------------------------------------- Estado global
volatile uint8_t  comandoAtual    = CMD_PARADO;
volatile uint32_t ultimoPacoteMs  = 0;
volatile bool     jaRecebeu       = false;

const uint32_t TIMEOUT_MS = 300;

// -------------------------------------------------------- Callback ESP-NOW
void receive(const uint8_t *mac, const uint8_t *data, int len) {
    if (len < 1) return;

    uint8_t cmd = data[0];
    if (cmd > CMD_PARADO) return;    // valor inválido, ignora

    comandoAtual   = cmd;
    ultimoPacoteMs = millis();
    jaRecebeu      = true;
}

// -------------------------------------------------------- Aplicação dos motores
void aplicarMotores(uint8_t cmd) {
    switch (cmd) {
        case CMD_PARADO:
            ledcWrite(canalMotorA, 0);
            ledcWrite(canalMotorB, 0);
            digitalWrite(m1a, LOW);
            digitalWrite(m1b, LOW);
            digitalWrite(m2a, LOW);
            digitalWrite(m2b, LOW);
            break;

        case CMD_FRENTE:
            ledcWrite(canalMotorA, 255);
            ledcWrite(canalMotorB, 255);
            digitalWrite(m1a, LOW);
            digitalWrite(m1b, HIGH);
            digitalWrite(m2a, LOW);
            digitalWrite(m2b, HIGH);
            break;

        case CMD_RE:
            ledcWrite(canalMotorA, 255);
            ledcWrite(canalMotorB, 255);
            digitalWrite(m1a, HIGH);
            digitalWrite(m1b, LOW);
            digitalWrite(m2a, HIGH);
            digitalWrite(m2b, LOW);
            break;

        case CMD_DIREITA:
            ledcWrite(canalMotorA, 255);
            ledcWrite(canalMotorB, 255);
            digitalWrite(m1a, LOW);
            digitalWrite(m1b, HIGH);
            digitalWrite(m2a, HIGH);
            digitalWrite(m2b, LOW);
            break;

        case CMD_ESQUERDA:
            ledcWrite(canalMotorA, 255);
            ledcWrite(canalMotorB, 255);
            digitalWrite(m1a, HIGH);
            digitalWrite(m1b, LOW);
            digitalWrite(m2a, LOW);
            digitalWrite(m2b, HIGH);
            break;

        case CMD_NORDESTE:
            ledcWrite(canalMotorA, 190);
            ledcWrite(canalMotorB, 255);
            digitalWrite(m1a, LOW);
            digitalWrite(m1b, HIGH);
            digitalWrite(m2a, LOW);
            digitalWrite(m2b, HIGH);
            break;

        case CMD_NOROESTE:
            ledcWrite(canalMotorA, 255);
            ledcWrite(canalMotorB, 190);
            digitalWrite(m1a, LOW);
            digitalWrite(m1b, HIGH);
            digitalWrite(m2a, LOW);
            digitalWrite(m2b, HIGH);
            break;

        case CMD_SUDESTE:
            ledcWrite(canalMotorA, 190);
            ledcWrite(canalMotorB, 255);
            digitalWrite(m1a, HIGH);
            digitalWrite(m1b, LOW);
            digitalWrite(m2a, HIGH);
            digitalWrite(m2b, LOW);
            break;

        case CMD_SUDOESTE:
            ledcWrite(canalMotorA, 255);
            ledcWrite(canalMotorB, 190);
            digitalWrite(m1a, HIGH);
            digitalWrite(m1b, LOW);
            digitalWrite(m2a, HIGH);
            digitalWrite(m2b, LOW);
            break;

        default:
            ledcWrite(canalMotorA, 0);
            ledcWrite(canalMotorB, 0);
            break;
    }
}

// -------------------------------------------------------- Setup
void setup() {
    Serial.begin(115200);
    delay(200);

    // PWM
    ledcSetup(canalMotorA, freq, bits);
    ledcAttachPin(pwmMotorA, canalMotorA);

    ledcSetup(canalMotorB, freq, bits);
    ledcAttachPin(pwmMotorB, canalMotorB);

    // Motores
    pinMode(m1a, OUTPUT);
    pinMode(m1b, OUTPUT);
    pinMode(m2a, OUTPUT);
    pinMode(m2b, OUTPUT);

    // Estado inicial: parado
    aplicarMotores(CMD_PARADO);

    // ESP-NOW
    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    Serial.print("MAC do Robô: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("Erro ao iniciar ESP-NOW");
        return;
    }

    esp_now_register_recv_cb(receive);
    Serial.println("Robô pronto. Aguardando comandos...");
}

// -------------------------------------------------------- Loop
void loop() {
    static uint8_t ultimoCmdAplicado = 0xFF;


    if (jaRecebeu && (millis() - ultimoPacoteMs > TIMEOUT_MS)) {
        if (comandoAtual != CMD_PARADO) {
            Serial.println("Timeout - parando por segurança");
            comandoAtual = CMD_PARADO;
        }
    }

    if (comandoAtual != ultimoCmdAplicado) {
        aplicarMotores(comandoAtual);
        Serial.print("Comando: ");
        Serial.println(nomeComando(comandoAtual));
        ultimoCmdAplicado = comandoAtual;
    }

    delay(20);
}