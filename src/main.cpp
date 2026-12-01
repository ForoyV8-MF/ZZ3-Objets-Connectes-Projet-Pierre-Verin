#include <Arduino.h>
#include "LoRaWan-Arduino.h"
#include <SPI.h>
#include <Wire.h>
#include "SparkFun_SHTC3.h"
#include <EEPROM.h>

#define LED_PIN 12
#define EEPROM_SIZE 512
#define EEPROM_MAGIC 0x41543032

bool doOTAA = true;
#define LORAWAN_DATARATE DR_0
#define LORAWAN_TX_POWER TX_POWER_5
#define JOINREQ_NBTRIALS 3
DeviceClass_t g_CurrentClass = CLASS_A;
LoRaMacRegion_t g_CurrentRegion = LORAMAC_REGION_EU868;
lmh_confirm g_CurrentConfirm = LMH_UNCONFIRMED_MSG;
uint8_t gAppPort = 1;

static lmh_param_t g_lora_param_init = {
  LORAWAN_ADR_OFF, 
  LORAWAN_DATARATE, 
  LORAWAN_PUBLIC_NETWORK, 
  JOINREQ_NBTRIALS, 
  LORAWAN_TX_POWER, 
  LORAWAN_DUTYCYCLE_OFF
};

struct DeviceConfig {
  uint32_t magic;
  uint8_t devEui[8];
  uint8_t appEui[8];
  uint8_t appKey[16];
  uint32_t customAppKey[4]; // Clé de chiffrement applicative XTEA
} config;

// Valeurs de secours si l'EEPROM est vierge
const DeviceConfig defaultConfig = {
  EEPROM_MAGIC,
  {0xE6, 0x60, 0x84, 0x51, 0x53, 0x3B, 0x7E, 0x22},
  {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
  {0xD4, 0x9B, 0x39, 0x46, 0x4A, 0x04, 0xA4, 0xAF, 0x26, 0x8A, 0xAE, 0x45, 0xBC, 0x17, 0x3B, 0xE9},
  {0xA1B2C3D4, 0xE5F60718, 0x99887766, 0x55443322} // Ta clé applicative XTEA
};

// Forward declarations
static void lorawan_has_joined_handler(void);
static void lorawan_join_failed_handler(void);
static void lorawan_rx_handler(lmh_app_data_t *app_data);
static void lorawan_confirm_class_handler(DeviceClass_t Class);
static void send_lora_frame(void);

static lmh_callback_t g_lora_callbacks = {
  BoardGetBatteryLevel, 
  BoardGetUniqueId, 
  BoardGetRandomSeed,
  lorawan_rx_handler, 
  lorawan_has_joined_handler, 
  lorawan_confirm_class_handler, 
  lorawan_join_failed_handler
};

// === TES VRAIES CLES ===
uint8_t nodeDeviceEUI[8] = {0xE6, 0x60, 0x84, 0x51, 0x53, 0x3B, 0x7E, 0x22};
uint8_t nodeAppEUI[8]    = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint8_t nodeAppKey[16]   = {0xD4, 0x9B, 0x39, 0x46, 0x4A, 0x04, 0xA4, 0xAF, 
                            0x26, 0x8A, 0xAE, 0x45, 0xBC, 0x17, 0x3B, 0xE9};

#define LORAWAN_APP_DATA_BUFF_SIZE 64
#define LORAWAN_APP_INTERVAL 20000 // Envoi toutes les 20 secondes
static uint8_t m_lora_app_data_buffer[LORAWAN_APP_DATA_BUFF_SIZE];
static lmh_app_data_t m_lora_app_data = {m_lora_app_data_buffer, 0, 0, 0, 0};

TimerEvent_t appTimer;
static uint32_t count = 0;
static uint32_t count_fail = 0;

SHTC3 mySHTC3;

void tx_lora_periodic_handler(void) {
  TimerSetValue(&appTimer, LORAWAN_APP_INTERVAL);
  TimerStart(&appTimer);
  Serial.println("\n[Timer] Declenchement envoi de trame...");
  send_lora_frame();
}

uint32_t timers_init(void) {
  TimerInit(&appTimer, tx_lora_periodic_handler);
  return 0;
}

void loadConfig() {
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(0, config);
  if (config.magic != EEPROM_MAGIC) {
    config = defaultConfig;
    EEPROM.put(0, config);
    EEPROM.commit();
  }
}

void saveConfig() {
  config.magic = EEPROM_MAGIC;
  EEPROM.put(0, config);
  EEPROM.commit();
}

bool hexStringToBytes(String hex, uint8_t *bytes, int len) {
  hex.trim();
  if ((int)hex.length() != len * 2) return false;
  for (int i = 0; i < len; i++) {
    bytes[i] = (uint8_t) strtol(hex.substring(i * 2, i * 2 + 2).c_str(), NULL, 16);
  }
  return true;
}

void processATCommand(String cmd) {
  cmd.trim();
  if (cmd == "AT") {
    Serial.println("OK");
  } 
  else if (cmd == "AT+DEVEUI?") {
    Serial.print("+DEVEUI: ");
    for (int i = 0; i < 8; i++) Serial.printf("%02X", config.devEui[i]);
    Serial.println("\nOK");
  } 
  else if (cmd.startsWith("AT+DEVEUI=")) {
    if (hexStringToBytes(cmd.substring(10), config.devEui, 8)) {
      saveConfig();
      lmh_setDevEui(config.devEui);
      Serial.println("OK");
    } else Serial.println("ERROR");
  } 
  else if (cmd.startsWith("AT+APPKEY=")) {
    if (hexStringToBytes(cmd.substring(10), config.appKey, 16)) {
      saveConfig();
      lmh_setAppKey(config.appKey);
      Serial.println("OK");
    } else Serial.println("ERROR");
  } 
  else if (cmd == "AT+JOIN") {
    lmh_join();
    Serial.println("OK");
  } 
  else {
    Serial.println("ERROR");
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  pinMode(WB_IO2, OUTPUT);
  digitalWrite(WB_IO2, HIGH); // Alimentation capteur SHTC3

  // Attente USB active
  Serial.begin(115200);
  time_t timeout = millis();
  while (!Serial && (millis() - timeout < 3000));

  Serial.println("\n=====================================");
  Serial.println("  RAK11300 LoRaWAN - SHTC3 Test  ");
  Serial.println("=====================================");

  // Init SHTC3
  Wire.begin();
  if (mySHTC3.begin() == SHTC3_Status_Nominal) {
    Serial.println("[Capteur] SHTC3 OK !");
  } else {
    Serial.println("[Capteur] Warning : SHTC3 non repondu !");
  }

  // Initialisation des Timers
  timers_init();

  loadConfig();
  lmh_setDevEui(config.devEui);
  lmh_setAppEui(config.appEui);
  lmh_setAppKey(config.appKey);


  uint32_t hw_err = lora_rak11300_init();
  Serial.printf("[Radio] Init SX1262 -> %d\n", hw_err);

  // 2. Initialisation de la pile LoRaMAC
  uint32_t err_code = lmh_init(&g_lora_callbacks, g_lora_param_init, doOTAA, g_CurrentClass, g_CurrentRegion);
  if (err_code != 0) {
    Serial.printf("lmh_init failed - %d\n", err_code);
    return;
  }

  delay(100);

  Serial.println("[LoRaWAN] Envoi de la demande Join Request...");
  digitalWrite(LED_PIN, LOW);
  lmh_join();
}

void loop() {
  static uint32_t last_status = 0;
if (millis() - last_status > 5000) {
  last_status = millis();
  if (lmh_join_status_get() != LMH_SET) {
    Serial.println("[LoRaWAN] En attente de reponse Join de la gateway...");
  }
}

  // Écoute des commandes AT sur le terminal série USB
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    processATCommand(command);
  }
}

void lorawan_has_joined_handler(void) {
  Serial.println("\n[LoRaWAN] >>> JOIN SUCCEEDED ! <<<");
  lmh_error_status ret = lmh_class_request(g_CurrentClass);
  if (ret == LMH_SUCCESS) {
    delay(1000);
    TimerSetValue(&appTimer, LORAWAN_APP_INTERVAL);
    TimerStart(&appTimer);
    send_lora_frame(); // Envoi immediat
  }
}

static void lorawan_join_failed_handler(void) {
  Serial.println("\n[LoRaWAN] >>> OTAA JOIN FAILED ! <<<");
  Serial.println("Tentative de relance du Join dans 10s...");
  delay(10000);
  lmh_join(); // Relance propre une fois le cycle d'attente ecoulé
}

void lorawan_rx_handler(lmh_app_data_t *app_data) {
  Serial.printf("[LoRaWAN] RX Port %d, Taille %d, RSSI %d, SNR %d\n",
                app_data->port, app_data->buffsize, app_data->rssi, app_data->snr);
}

void lorawan_confirm_class_handler(DeviceClass_t Class) {
  Serial.printf("[LoRaWAN] Passage en classe %c effectue\n", "ABC"[Class]);
}

static const uint32_t CUSTOM_APP_KEY[4] = {
    0xA1B2C3D4, 0xE5F60718, 0x99887766, 0x55443322
};

// Algorithme de chiffrement XTEA (32 cycles)
void xtea_encrypt(uint32_t num_rounds, uint32_t v[2], uint32_t const key[4]) {
    uint32_t v0 = v[0], v1 = v[1], sum = 0, delta = 0x9E3779B9;
    for (uint32_t i = 0; i < num_rounds; i++) {
        v0 += (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + key[sum & 3]);
        sum += delta;
        v1 += (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + key[(sum >> 11) & 3]);
    }
    v[0] = v0; 
    v[1] = v1;
}

// Algorithme de déchiffrement XTEA (32 cycles)
void xtea_decrypt(uint32_t num_rounds, uint32_t v[2], uint32_t const key[4]) {
    uint32_t v0 = v[0], v1 = v[1], delta = 0x9E3779B9;
    uint32_t sum = delta * num_rounds;
    for (uint32_t i = 0; i < num_rounds; i++) {
        v1 -= (((v0 << 4) ^ (v0 >> 5)) + v0) ^ (sum + key[(sum >> 11) & 3]);
        sum -= delta;
        v0 -= (((v1 << 4) ^ (v1 >> 5)) + v1) ^ (sum + key[sum & 3]);
    }
    v[0] = v0; 
    v[1] = v1;
}

void send_lora_frame(void) {
  if (lmh_join_status_get() != LMH_SET) {
    Serial.println("[LoRaWAN] Pas encore connecte, abandon envoi.");
    return;
  }

  // 1. Lecture du capteur SHTC3
  mySHTC3.update();
  float temp_f = mySHTC3.toDegC();
  float hum_f  = mySHTC3.toPercent();

  Serial.printf("[Capteur] Temp: %.2f C | Hum: %.2f %%\n", temp_f, hum_f);

  int16_t temp = (int16_t)(temp_f * 100);
  uint16_t hum = (uint16_t)(hum_f * 100);

  // 2. Préparation du payload brut (4 octets utiles + 4 octets de bourrage pour atteindre 8 octets XTEA)
  uint8_t raw_payload[8] = {0};
  raw_payload[0] = (uint8_t)(temp >> 8);
  raw_payload[1] = (uint8_t)(temp & 0xFF);
  raw_payload[2] = (uint8_t)(hum >> 8);
  raw_payload[3] = (uint8_t)(hum & 0xFF);
  // Octets de remplissage / signature applicative
  raw_payload[4] = 0xAA; 
  raw_payload[5] = 0xBB;
  raw_payload[6] = 0xCC;
  raw_payload[7] = 0xDD;

  // 3. Chiffrement XTEA
  uint32_t block[2];
  block[0] = ((uint32_t)raw_payload[0] << 24) | ((uint32_t)raw_payload[1] << 16) | 
             ((uint32_t)raw_payload[2] << 8)  | (uint32_t)raw_payload[3];
  block[1] = ((uint32_t)raw_payload[4] << 24) | ((uint32_t)raw_payload[5] << 16) | 
             ((uint32_t)raw_payload[6] << 8)  | (uint32_t)raw_payload[7];

  xtea_encrypt(32, block, config.customAppKey);

  // 4. Copie des octets chiffrés dans le buffer LoRaWAN
  m_lora_app_data.port = gAppPort;
  m_lora_app_data.buffer[0] = (uint8_t)(block[0] >> 24);
  m_lora_app_data.buffer[1] = (uint8_t)(block[0] >> 16);
  m_lora_app_data.buffer[2] = (uint8_t)(block[0] >> 8);
  m_lora_app_data.buffer[3] = (uint8_t)(block[0] & 0xFF);
  m_lora_app_data.buffer[4] = (uint8_t)(block[1] >> 24);
  m_lora_app_data.buffer[5] = (uint8_t)(block[1] >> 16);
  m_lora_app_data.buffer[6] = (uint8_t)(block[1] >> 8);
  m_lora_app_data.buffer[7] = (uint8_t)(block[1] & 0xFF);
  m_lora_app_data.buffsize = 8;

  // Affichage de contrôle dans le terminal
  Serial.print("[Chiffrement] Payload CHIFFRE : ");
  for (int i = 0; i < 8; i++) Serial.printf("%02X ", m_lora_app_data.buffer[i]);
  Serial.println();

  // 5. Envoi
  lmh_error_status err = lmh_send(&m_lora_app_data, g_CurrentConfirm);
  Serial.printf("[LoRaWAN] Envoi trame -> statut: %d\n", err);
}