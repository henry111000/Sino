// /src/esp32_sinos_firmware.ino
// ESP32 + WiFiManager + SPIFFS + AsyncWebServer/WebSocket + Preferences + Controle 3 sinos
// Sirva /data/index.html via SPIFFS como dashboard (WebSocket em "/ws")

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <SPIFFS.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <DNSServer.h>
#include <ESPAsyncWiFiManager.h>

// ====================== LOG ======================
#define DEBUG true
#if DEBUG
  #define LOGF(fmt, ...) do { Serial.printf(fmt, ##__VA_ARGS__); wsLogf('I', fmt, ##__VA_ARGS__); } while(0)
  #define LOGW(fmt, ...) do { Serial.printf(fmt, ##__VA_ARGS__); wsLogf('W', fmt, ##__VA_ARGS__); } while(0)
  #define LOGE(fmt, ...) do { Serial.printf(fmt, ##__VA_ARGS__); wsLogf('E', fmt, ##__VA_ARGS__); } while(0)
#else
  #define LOGF(fmt, ...)
  #define LOGW(fmt, ...)
  #define LOGE(fmt, ...)
#endif

// ====================== HARDWARE/CONTROLE ======================
constexpr int QTD_SINOS = 3;
constexpr unsigned long TEMPO_DEBOUNCE = 50;
unsigned long TEMPO_MAXIMO_SEGURANCA = 2000; // configurável

// Botão físico para forçar modo AP/Portal do WiFi (ativo em LOW)
#define PIN_AP_BUTTON 13
#define AP_BUTTON_ACTIVE LOW

struct SinoConfig {
  uint8_t pinoBotao;
  uint8_t pinoSentido;
  uint8_t pinoContatora;
  bool invBotao;
  bool invSentido;
  unsigned long tempoKick;
  unsigned long tempoImpulso;
};

struct EntradaDebounce {
  bool valorEstavel = false;
  bool valorAnterior = false;
  unsigned long ultimaMudanca = 0;
};

struct SinoEstado {
  bool motorLigado = false;
  bool pulsoKickAtivo = false;
  bool jaDeuKick = false;
  bool aguardandoInversao = false;

  unsigned long ultimoAcionamento = 0;
  unsigned long duracaoPulso = 0;

  EntradaDebounce botao;
  EntradaDebounce sentido;
};

// Pinos (ajuste ao seu hardware)
SinoConfig sinos[QTD_SINOS] = {
  { 0,  2, 27, false, false, 500, 300 },
  { 5, 12, 32, false, false, 500, 300 },
  {14, 25, 33, false, false, 500, 300 }
};

SinoEstado estado[QTD_SINOS];

// ====================== REDE/WS/API ======================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
Preferences prefs;
unsigned long bootMillis = 0;
unsigned long lastUptimePush = 0;
const char* HOSTNAME = "sinos";

// ---- helpers WS/log ----
void wsBroadcastJson(const JsonDocument &doc) {
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

void wsLog(char level, const char *msg) {
  StaticJsonDocument<256> d; d["type"] = "log"; d["level"] = String(level); d["msg"] = msg; wsBroadcastJson(d);
}

void wsLogf(char level, const char *fmt, ...) {
  char buf[256]; va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  wsLog(level, buf);
}

// ====================== UTIL ======================
static inline bool lerEntradaPino(uint8_t pino, bool invertido) {
  bool valor = digitalRead(pino);
  return invertido ? !valor : valor;
}

static inline bool lerComDebounce(EntradaDebounce &e, uint8_t pino, bool inv, unsigned long agora) {
  bool leitura = lerEntradaPino(pino, inv);
  if (leitura != e.valorAnterior) { e.ultimaMudanca = agora; e.valorAnterior = leitura; }
  if (agora - e.ultimaMudanca > TEMPO_DEBOUNCE) e.valorEstavel = leitura;
  return e.valorEstavel;
}

// ====================== CONTROLE MOTOR ======================
void ligarMotor(int i) {
  if (!estado[i].motorLigado) {
    if (!estado[i].jaDeuKick) {
      estado[i].pulsoKickAtivo = true;
      estado[i].duracaoPulso = sinos[i].tempoKick;
      estado[i].jaDeuKick = true;
    } else {
      estado[i].pulsoKickAtivo = false;
      estado[i].duracaoPulso = sinos[i].tempoImpulso;
    }
  }
  digitalWrite(sinos[i].pinoContatora, LOW); // ativa contatora
  estado[i].motorLigado = true;
  estado[i].ultimoAcionamento = millis();
  LOGF("Sino %d: Motor ligado (%s)\n", i + 1, estado[i].pulsoKickAtivo ? "kick" : "impulso");

  StaticJsonDocument<256> d; d["type"] = "update"; JsonObject c = d.createNestedObject("changes");
  c["i"] = i; c["motorLigado"] = true; c["pulsoKickAtivo"] = estado[i].pulsoKickAtivo; c["duracaoPulso"] = estado[i].duracaoPulso; c["ultimoAcionamento"] = estado[i].ultimoAcionamento; wsBroadcastJson(d);
}

void desligarMotor(int i) {
  digitalWrite(sinos[i].pinoContatora, HIGH); // desativa contatora
  estado[i].motorLigado = false;
  LOGF("Sino %d: Motor desligado (%s)\n", i + 1, estado[i].pulsoKickAtivo ? "fim do kick" : "fim do impulso");
  estado[i].pulsoKickAtivo = false;

  StaticJsonDocument<192> d; d["type"] = "update"; JsonObject c = d.createNestedObject("changes");
  c["i"] = i; c["motorLigado"] = false; c["pulsoKickAtivo"] = false; wsBroadcastJson(d);
}

// ====================== PROCESSO ======================
void processaSino(int i, unsigned long agora) {
  bool botao   = lerComDebounce(estado[i].botao,   sinos[i].pinoBotao,   sinos[i].invBotao,   agora);
  bool sentido = lerComDebounce(estado[i].sentido, sinos[i].pinoSentido, sinos[i].invSentido, agora);

  static bool lastBotao[QTD_SINOS] = {0};
  static bool lastSentido[QTD_SINOS] = {0};
  if (botao != lastBotao[i] || sentido != lastSentido[i]) {
    lastBotao[i] = botao; lastSentido[i] = sentido;
    StaticJsonDocument<192> d; d["type"] = "update"; JsonObject c = d.createNestedObject("changes");
    c["i"] = i; c["botao"] = botao; c["sentido"] = sentido; wsBroadcastJson(d);
  }

  if (botao) {
    if (estado[i].aguardandoInversao) {
      if (!sentido) { estado[i].aguardandoInversao = false; LOGF("Sino %d: Inversão detectada\n", i + 1);
        StaticJsonDocument<128> d; d["type"] = "update"; JsonObject c = d.createNestedObject("changes"); c["i"] = i; c["aguardandoInversao"] = false; wsBroadcastJson(d);
      } else { return; }
    }

    if (!estado[i].motorLigado) {
      if (estado[i].jaDeuKick && !sentido) { LOGF("Sino %d: Sentido incorreto, aguardando...\n", i + 1); return; }
      ligarMotor(i);
    }

    if (estado[i].motorLigado) {
      unsigned long t = agora - estado[i].ultimoAcionamento;
      if (t >= estado[i].duracaoPulso || t >= TEMPO_MAXIMO_SEGURANCA) {
        bool eraKick = estado[i].pulsoKickAtivo;
        desligarMotor(i);
        if (!eraKick) { estado[i].aguardandoInversao = true; LOGF("Sino %d: Aguardando inversão\n", i + 1);
          StaticJsonDocument<128> d; d["type"] = "update"; JsonObject c = d.createNestedObject("changes"); c["i"] = i; c["aguardandoInversao"] = true; wsBroadcastJson(d);
        }
      }
    }
  } else {
    if (estado[i].motorLigado) { desligarMotor(i); LOGF("Sino %d: Botão desligado\n", i + 1); }
    estado[i].jaDeuKick = false;
    if (estado[i].aguardandoInversao) { estado[i].aguardandoInversao = false; StaticJsonDocument<128> d; d["type"] = "update"; JsonObject c = d.createNestedObject("changes"); c["i"] = i; c["aguardandoInversao"] = false; wsBroadcastJson(d); }
  }
}

// ====================== SNAPSHOT/PREFS ======================
void sendSnapshot(AsyncWebSocketClient *client) {
  StaticJsonDocument<1024> d;
  d["type"] = "snapshot";
  d["qtd"] = QTD_SINOS;
  d["uptime"] = millis() - bootMillis;
  d["tempoMaximoSeguranca"] = TEMPO_MAXIMO_SEGURANCA;
  JsonArray arr = d.createNestedArray("sinos");
  for (int i = 0; i < QTD_SINOS; i++) {
    JsonObject o = arr.createNestedObject();
    o["i"] = i;
    o["botao"] = estado[i].botao.valorEstavel;
    o["sentido"] = estado[i].sentido.valorEstavel;
    o["motorLigado"] = estado[i].motorLigado;
    o["pulsoKickAtivo"] = estado[i].pulsoKickAtivo;
    o["jaDeuKick"] = estado[i].jaDeuKick;
    o["aguardandoInversao"] = estado[i].aguardandoInversao;
    o["tempoKick"] = sinos[i].tempoKick;
    o["tempoImpulso"] = sinos[i].tempoImpulso;
    o["duracaoPulso"] = estado[i].duracaoPulso;
    o["ultimoAcionamento"] = estado[i].ultimoAcionamento;
  }
  String out; serializeJson(d, out);
  if (client) client->text(out); else ws.textAll(out);
}

void loadPrefs() {
  prefs.begin("sinos", true);
  TEMPO_MAXIMO_SEGURANCA = prefs.getUInt("seg", TEMPO_MAXIMO_SEGURANCA);
  for (int i = 0; i < QTD_SINOS; i++) {
    char k1[8], k2[8]; snprintf(k1, sizeof(k1), "k%d", i); snprintf(k2, sizeof(k2), "i%d", i);
    sinos[i].tempoKick = prefs.getUInt(k1, sinos[i].tempoKick);
    sinos[i].tempoImpulso = prefs.getUInt(k2, sinos[i].tempoImpulso);
  }
  prefs.end();
}

void savePrefsSino(int i) {
  prefs.begin("sinos", false);
  char k1[8], k2[8]; snprintf(k1, sizeof(k1), "k%d", i); snprintf(k2, sizeof(k2), "i%d", i);
  prefs.putUInt(k1, sinos[i].tempoKick);
  prefs.putUInt(k2, sinos[i].tempoImpulso);
  prefs.end();
}

void savePrefsSeg() {
  prefs.begin("sinos", false);
  prefs.putUInt("seg", TEMPO_MAXIMO_SEGURANCA);
  prefs.end();
}

// ====================== WS ======================
void handleWsMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if (!(info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT)) return;
  StaticJsonDocument<512> d; DeserializationError err = deserializeJson(d, data, len);
  if (err) { LOGE("WS JSON inválido: %s\n", err.c_str()); return; }
  const char *cmd = d["cmd"] | "";

  if (!strcmp(cmd, "sync")) { sendSnapshot(nullptr); return; }
  if (!strcmp(cmd, "ping")) { StaticJsonDocument<128> up; up["type"] = "update"; up["uptime"] = millis() - bootMillis; wsBroadcastJson(up); return; }
  if (!strcmp(cmd, "set_seg")) {
    unsigned long v = d["tempoMaximoSeguranca"] | TEMPO_MAXIMO_SEGURANCA;
    TEMPO_MAXIMO_SEGURANCA = v; savePrefsSeg();
    StaticJsonDocument<128> u; u["type"] = "update"; u["tempoMaximoSeguranca"] = TEMPO_MAXIMO_SEGURANCA; wsBroadcastJson(u);
    LOGF("Seguranca atualizada: %lu ms\n", TEMPO_MAXIMO_SEGURANCA); return;
  }

  int i = d["i"] | -1; if (i < 0 || i >= QTD_SINOS) return;
  if (!strcmp(cmd, "set_tempos")) {
    unsigned long tk = d["tempoKick"] | sinos[i].tempoKick;
    unsigned long ti = d["tempoImpulso"] | sinos[i].tempoImpulso;
    sinos[i].tempoKick = tk; sinos[i].tempoImpulso = ti; savePrefsSino(i);
    StaticJsonDocument<192> u; u["type"] = "update"; JsonObject c = u.createNestedObject("changes"); c["i"] = i; c["tempoKick"] = tk; c["tempoImpulso"] = ti; wsBroadcastJson(u);
    LOGF("Sino %d: tempos atualizados (kick=%lu, impulso=%lu)\n", i+1, tk, ti); return;
  }
  if (!strcmp(cmd, "kick")) {
    if (!estado[i].motorLigado) { estado[i].jaDeuKick = false; ligarMotor(i); }
    else { LOGW("Sino %d: Ignorado kick (motor já ligado)\n", i+1); }
    return;
  }
  if (!strcmp(cmd, "impulso")) {
    bool sentido = estado[i].sentido.valorEstavel;
    if (!estado[i].motorLigado && !estado[i].aguardandoInversao && sentido) { estado[i].jaDeuKick = true; ligarMotor(i); }
    else { LOGW("Sino %d: Impulso negado (regras não atendidas)\n", i+1); }
    return;
  }
  if (!strcmp(cmd, "stop")) { if (estado[i].motorLigado) desligarMotor(i); return; }
}

void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT: LOGF("WS Conectado: #%u\n", client->id()); sendSnapshot(client); break;
    case WS_EVT_DISCONNECT: LOGF("WS Desconectado: #%u\n", client->id()); break;
    case WS_EVT_DATA: handleWsMessage(arg, data, len); break;
    case WS_EVT_PONG:
    case WS_EVT_ERROR: break;
  }
}

// ====================== BACKUP API ======================
void handleBackupGET(AsyncWebServerRequest *req) {
  StaticJsonDocument<512> d; d["tempoMaximoSeguranca"] = TEMPO_MAXIMO_SEGURANCA; JsonArray arr = d.createNestedArray("sinos");
  for (int i=0;i<QTD_SINOS;i++){ JsonObject o=arr.createNestedObject(); o["i"]=i; o["tempoKick"]=sinos[i].tempoKick; o["tempoImpulso"]=sinos[i].tempoImpulso; }
  String out; serializeJsonPretty(d,out); req->send(200, "application/json", out);
}

void handleBackupPOST(AsyncWebServerRequest *req, uint8_t *data, size_t len, size_t index, size_t total) {
  if (index + len != total) return; // buffer único esperado
  StaticJsonDocument<1024> d; DeserializationError err = deserializeJson(d, data, len);
  if (err) { req->send(400, "application/json", String("{\"error\":\"") + err.c_str() + "\"}"); return; }
  if (d.containsKey("tempoMaximoSeguranca")) { TEMPO_MAXIMO_SEGURANCA = d["tempoMaximoSeguranca"].as<unsigned long>(); savePrefsSeg(); }
  if (d.containsKey("sinos")) {
    for (JsonObject o : d["sinos"].as<JsonArray>()) {
      int i = o["i"].as<int>(); if (i<0 || i>=QTD_SINOS) continue;
      if (o.containsKey("tempoKick")) sinos[i].tempoKick = o["tempoKick"].as<unsigned long>();
      if (o.containsKey("tempoImpulso")) sinos[i].tempoImpulso = o["tempoImpulso"].as<unsigned long>();
      savePrefsSino(i);
    }
  }
  req->send(200, "application/json", "{\"status\":\"ok\"}");
  sendSnapshot(nullptr);
}

// ====================== WiFi (ESPAsyncWiFiManager) ======================
void setupWiFi() {
  pinMode(PIN_AP_BUTTON, INPUT_PULLUP); 
  bool forceAP = (digitalRead(PIN_AP_BUTTON) == AP_BUTTON_ACTIVE);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);

  static DNSServer dns;
  static AsyncWiFiManager wm(&server, &dns);
  wm.setConfigPortalTimeout(180); // 3 min

  bool ok = false;
  if (forceAP) {
    Serial.println("[WiFi] Botão pressionado: iniciando Portal de Configuração");
    ok = wm.startConfigPortal("Sinos-Setup"); // força AP
  } else {
    ok = wm.autoConnect("Sinos-Setup");       // tenta conectar; se falhar, abre portal
  }

  if (!ok) {
    Serial.println("[WiFi] Portal expirou, reiniciando...");
    delay(500);
    ESP.restart();
  }

  Serial.printf("[WiFi] Conectado em %s, IP=%s\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
}

// ====================== SETUP ======================
void setup() {
  Serial.begin(115200);
  delay(100);
  bootMillis = millis();

  // FS
  if (!SPIFFS.begin(true)) { Serial.println("SPIFFS falhou"); } else { Serial.println("SPIFFS OK"); }

  // IOs
  for (int i = 0; i < QTD_SINOS; i++) {
    pinMode(sinos[i].pinoBotao, INPUT_PULLUP);
    pinMode(sinos[i].pinoSentido, INPUT_PULLUP);
    pinMode(sinos[i].pinoContatora, OUTPUT);
    digitalWrite(sinos[i].pinoContatora, HIGH);

    estado[i].botao.valorAnterior   = lerEntradaPino(sinos[i].pinoBotao, sinos[i].invBotao);
    estado[i].botao.valorEstavel    = estado[i].botao.valorAnterior;
    estado[i].botao.ultimaMudanca   = millis();

    estado[i].sentido.valorAnterior = lerEntradaPino(sinos[i].pinoSentido, sinos[i].invSentido);
    estado[i].sentido.valorEstavel  = estado[i].sentido.valorAnterior;
    estado[i].sentido.ultimaMudanca = millis();

    estado[i].motorLigado = false;
    estado[i].pulsoKickAtivo = false;
    estado[i].jaDeuKick = false;
    estado[i].aguardandoInversao = false;
    estado[i].duracaoPulso = sinos[i].tempoImpulso;
  }

  // Preferences
  loadPrefs();

  // WiFi via WiFiManager (suporta botão físico de AP)
  setupWiFi();

  // mDNS
  if (MDNS.begin(HOSTNAME)) { MDNS.addService("http", "tcp", 80); Serial.printf("mDNS: http://%s.local/\n", HOSTNAME); }

  // HTTP estático
  server.serveStatic("/", SPIFFS, "/").setDefaultFile("index.html");
  server.onNotFound([](AsyncWebServerRequest *req){ req->send(404, "text/plain", "Arquivo nao encontrado"); });

  // API backup
  server.on("/api/backup", HTTP_GET, handleBackupGET);
  server.on("/api/backup", HTTP_POST, [](AsyncWebServerRequest *req){}, NULL, handleBackupPOST);

  // WS
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.begin();
  Serial.println("HTTP server iniciado");
}

// ====================== LOOP ======================
void loop() {
  unsigned long agora = millis();
  for (int i = 0; i < QTD_SINOS; i++) processaSino(i, agora);

  if (agora - lastUptimePush > 1000) {
    lastUptimePush = agora;
    StaticJsonDocument<128> up; up["type"] = "update"; up["uptime"] = agora - bootMillis; wsBroadcastJson(up);
  }
  ws.cleanupClients();
}