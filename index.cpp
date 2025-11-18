#include <WiFi.h>
#include <HTTPClient.h>
#include <NimBLEDevice.h>

NimBLEServer* pServer = nullptr;
NimBLECharacteristic* pCharacteristic = nullptr;

bool bleInicializado = false;

#define SERVICE_UUID        ""
#define CHARACTERISTIC_UUID ""

bool usarWiFi = true;  

const char* wifiSsid = "";
const char* wifiPass = "";

const int analogPin = 34;      // KY-037 AO
const int sampleRateHz = 4000;
const int windowMs = 150;
const int calibSeconds = 3;

float thresholdFactor = 2.0;
float envelopeAlpha = 0.08;

int samplesPerWindow;
unsigned long samplePeriodMicros;
float ambientRMS = 0.0;
bool calibrated = false;
float envelope = 0.0;

bool eventoAtivo = false;
unsigned long inicioEvento = 0;
unsigned long fimEvento = 0;


void disparoViaWiFi() {
  Serial.println(">> Disparo via WiFi");

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi desconectado! Tentando reconectar...");
    WiFi.begin(wifiSsid, wifiPass);
    uint8_t tentativas = 0;
    while (WiFi.status() != WL_CONNECTED && tentativas < 20) {
      delay(200);
      tentativas++;
    }
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("Falha ao conectar ao WiFi.");
      return;
    }
  }
}


String getDataHoraAtual() {
  time_t now;
  struct tm timeinfo;
  char buffer[20]; // "2025-11-15 14:39:00"

  time(&now);
  localtime_r(&now, &timeinfo);

  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}

void enviarDisparoHTTP(float rms, float envelope, float threshold, float duracaoSegundos) {

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("ERRO: Sem WiFi, nao foi possivel enviar POST.");
    return;
  }

  HTTPClient http;
  http.begin("");
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(2000);

  String dataHora = getDataHoraAtual();

  String jsonBody = "{";
  jsonBody += "\"data_hora\":\"" + dataHora + "\",";
  jsonBody += "\"rms\":" + String(rms, 2) + ",";
  jsonBody += "\"envelope\":" + String(envelope, 2) + ",";
  jsonBody += "\"threshold\":" + String(threshold, 2) + ",";
  jsonBody += "\"duracaoSegundos\":" + String(duracaoSegundos, 2);
  jsonBody += "}";

  Serial.println("Enviando POST com JSON:");
  Serial.println(jsonBody);

  int code = http.POST(jsonBody);

  Serial.print("HTTP código = ");
  Serial.println(code);

  if (code > 0) {
    Serial.print("Resposta do servidor: ");
    Serial.println(http.getString());
  }

  http.end();
}


void disparoViaBLE() {
  Serial.println(">> Disparo via BLE");

  // Inicialização BLE 
  if (!bleInicializado) {

    Serial.println("Inicializando BLE...");

    NimBLEDevice::init("MOTO G52");  // nome do dispositivo BLE
    NimBLEDevice::setPower(ESP_PWR_LVL_P7);  // potência de transmissão

    pServer = NimBLEDevice::createServer();

    NimBLEService* pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );

    pCharacteristic->setValue("READY");
    pService->start();

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    //pAdvertising->setScanResponseData(true);
    NimBLEDevice::startAdvertising();

    Serial.println("BLE pronto e anunciando.");
    bleInicializado = true;
  }

  if (pServer->getConnectedCount() == 0) {
    Serial.println("Nenhum dispositivo BLE conectado. (Nada enviado)");
    return;
  }

  Serial.println("Enviando notificação BLE: DISPARO");
  pCharacteristic->setValue("DISPARO");
  pCharacteristic->notify();

  delay(10); 
}

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println("Inicializando WiFi...");
  WiFi.begin(wifiSsid, wifiPass);

  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(300);
  }
  Serial.println("\nWiFi conectado!");

  Serial.println("Sincronizando NTP...");
  configTime(-3 * 3600, 0, "pool.ntp.org");
  time_t now = time(nullptr);

  while (now < 100000) {
    Serial.print(".");
    delay(500);
    now = time(nullptr);
  }
  Serial.println("\nNTP sincronizado!");

  Serial.println("=== KY-037 RMS/Envelope detector ===");
  analogSetAttenuation(ADC_11db);

  samplesPerWindow = max(8, (sampleRateHz * windowMs) / 1000);
  samplePeriodMicros = 1000000UL / sampleRateHz;

  Serial.print("Calibrando ambiente por ");
  Serial.print(calibSeconds);
  Serial.println(" segundos. Mantenha silêncio.");
}


void loop() {
  static unsigned long calibStart = millis();

  unsigned long t0 = micros();
  uint32_t sumSq = 0;

  for (int i = 0; i < samplesPerWindow; ++i) {
    int v = analogRead(analogPin);
    float centered = (float)v - 2048.0;
    sumSq += (uint32_t)(centered * centered);

    unsigned long next = t0 + (i+1) * samplePeriodMicros;
    while (micros() < next) {}
  }

  float rms = sqrt((float)sumSq / samplesPerWindow);
  envelope = envelope*(1.0 - envelopeAlpha) + rms*envelopeAlpha;


  // ================================
  // CALIBRAÇÃO
  // ================================
  if (!calibrated) {
    if ((millis() - calibStart) < calibSeconds * 1000UL) {
      ambientRMS = (ambientRMS == 0.0) ? rms : (ambientRMS*0.95 + rms*0.05);
      Serial.print(".");
      delay(100);
      return;
    } else {
      calibrated = true;
      if (ambientRMS == 0.0) ambientRMS = rms;

      Serial.println("\nCalibração concluída!");
      Serial.print("Ruído ambiente RMS = ");
      Serial.println(ambientRMS, 2);
    }
  }

  float threshold = ambientRMS * thresholdFactor;

  Serial.print("RMS=");
  Serial.print(rms,1);
  Serial.print("  ENV=");
  Serial.print(envelope,1);
  Serial.print("  TH=");
  Serial.print(threshold,1);
  Serial.print("  -> ");


  // =====================================================
  //       DETECÇÃO DE EVENTO COM DURAÇÃO (≥ 3s)
  // =====================================================
  bool somAlto = (envelope > threshold);

  if (somAlto && !eventoAtivo) {
    // Evento começou
    eventoAtivo = true;
    inicioEvento = millis();
    Serial.println(">>> INÍCIO DO EVENTO >>>");
  }

  if (!somAlto && eventoAtivo) {

    fimEvento = millis();
    eventoAtivo = false;

    float duracaoSegundos = (fimEvento - inicioEvento) / 1000.0;
    Serial.print("<<< FIM DO EVENTO - Duração: ");
    Serial.print(duracaoSegundos, 2);
    Serial.println("s >>>");

    if (duracaoSegundos >= 3.0) {
      Serial.println(">> EVENTO VÁLIDO! Enviando ao servidor...");

      enviarDisparoHTTP(rms, envelope, threshold, duracaoSegundos);

      if (usarWiFi) {
        disparoViaWiFi();
      } else {
        disparoViaBLE();
      }

    } else {
      Serial.println(">> Evento ignorado (menos de 3s).");
    }
  }

  if (!somAlto && !eventoAtivo) {
    Serial.println("");
  }

  delay(20);
}