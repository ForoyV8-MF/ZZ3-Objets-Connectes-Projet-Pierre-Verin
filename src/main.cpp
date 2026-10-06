#include <Arduino.h>
#include <Wire.h>
#include "SparkFun_SHTC3.h"
#include <LoRaWan-Arduino.h>

#define LED_PIN 12 // LED verte WisBlock

uint8_t nodeDeviceEUI[8] = {0xE6, 0x60, 0x84, 0x51, 0x53, 0x3B, 0x7E, 0x22};
uint8_t nodeAppEUI[8]    = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint8_t nodeAppKey[16]   = {0xD4, 0x9B, 0x39, 0x46, 0x4A, 0x04, 0xA4, 0xAF, 
                            0x26, 0x8A, 0xAE, 0x45, 0xBC, 0x17, 0x3B, 0xE9};

SHTC3 mySHTC3;
bool lora_started = false;

void lorawan_has_joined_handler(void) {
  Serial.println("\n[LoRaWAN] >>> REJOINT AVEC SUCCES (Network Joined) ! <<<");
}
void lorawan_rx_handler(lmh_app_data_t *app_data) {}
void lorawan_confirm_class_handler(DeviceClass_t Class) {}

static lmh_callback_t lora_callbacks = {
  BoardGetBatteryLevel,
  BoardGetUniqueId,
  BoardGetRandomSeed,
  lorawan_rx_handler,
  lorawan_has_joined_handler,
  lorawan_confirm_class_handler
};

static lmh_param_t lora_param_init = {
  false, 3, true, 1, 0, false
};

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // Allume la LED verte immédiatement

  pinMode(WB_IO2, OUTPUT);
  digitalWrite(WB_IO2, HIGH); // Alimentation capteur

  Serial.begin(115200);

  // Clignotement de vie pendant 3 secondes pour laisser l'USB s'énumérer sous Windows
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(500);
  }

  Serial.println("\n=================================");
  Serial.println("  RAK11300 : DEMARRAGE SECURISE  ");
  Serial.println("=================================");

  Wire.begin();
  if (mySHTC3.begin() == SHTC3_Status_Nominal) {
    Serial.println("[Capteur] SHTC3 operationnel !");
  } else {
    Serial.println("[Capteur] SHTC3 non detecte (verifiez les broches)");
  }
}

void loop() {
  // 1. Initialisation LoRaWAN différée après l'établissement du port série
  if (!lora_started && millis() > 4000) {
    lora_started = true;
    Serial.println("[LoRaWAN] Demarrage de la puce SX1262...");
    
    lora_rak11300_init();
    
    if (lmh_init(&lora_callbacks, lora_param_init, true, CLASS_A, LORAMAC_REGION_EU868) == 0) {
      lmh_setDevEui(nodeDeviceEUI);
      lmh_setAppEui(nodeAppEUI);
      lmh_setAppKey(nodeAppKey);
      Serial.println("[LoRaWAN] Envoi de la demande d'association (Join Request)...");
      lmh_join();
    } else {
      Serial.println("[LoRaWAN] Erreur lmh_init !");
    }
  }

  // 2. Témoin d'activité (clignotement régulier)
  static uint32_t last_blink = 0;
  if (millis() - last_blink > 1000) {
    last_blink = millis();
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));

    if (lora_started) {
      Serial.printf("[LoRaWAN] Etat du Join : %d (0=attente, 1=connecte, 2=echec/retry)\n", lmh_join_status_get());
      if (lmh_join_status_get() == 2) {
        Serial.println("[LoRaWAN] Renouvellement de la requete Join...");
        lmh_join();
      }
    }
  }

  delay(50);
}