/***************************
 * AM-032 / ESP32 - Walkie-talkie ESP-NOW
 * OLED SSD1306 128x64
 *
 * SPRINT 2 (completa)
 *  - MAC de cada placa: mostrado no Serial e na tela
 *  - Struct de dados do ESP-NOW (Pacote)
 *  - Callbacks de envio e recebimento
 *  - Teste Ping-Pong com RTT (tempo de ida e volta)
 *  - RSSI do link ESP-NOW convertido em barra com porcentagem
 *  - DoD: duas placas trocando telemetria (bateria, RSSI, estado)
 *
 * SPRINT 5 (parcial)
 *  - Sincronização de estados TX/RX (half-duplex) para evitar colisões
 *  - Display mostrando FALANDO / ESCUTANDO (áudio ainda simulado)
 *
 * MESMO CÓDIGO NAS DUAS PLACAS: elas se encontram sozinhas por broadcast
 * e depois passam a conversar só entre si (unicast).
 *
 * Bateria:
 * BATERIA/VCC --- 100k --- GPIO34 --- 100k --- GND
 *
 * Botão PTT (aperte para falar):
 * GPIO26 --- [botão] --- GND   (pull-up interno, LOW = pressionado)
 *
 * Layout da tela:
 * y=0   3.20 V  100%            [icone bateria]
 * y=12  LINK [=========    ]    75%
 * y=24  PAR 3.18V 87% 12ms
 * y=36  0C:B8:15:C4:D9:CC
 * y=50  FALANDO / ESCUTANDO + VU         [mic]
 *
 ***************************/

#include <Wire.h>
#include "SSD1306Wire.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_idf_version.h"

// ============================================================
// CONFIGURAÇÕES DO RÁDIO
// ============================================================

// As duas placas precisam estar no mesmo canal
#define CANAL_ESPNOW 1

// ID do projeto: placas com ID diferente são ignoradas.
// Se outra equipe usar este mesmo código, mudem este número.
#define GRUPO_ID 0xA032

#define INTERVALO_PING       1000   // ping + telemetria (ms)
#define INTERVALO_HEARTBEAT  200    // reenvio do estado enquanto FALANDO (ms)
#define TIMEOUT_ESTADO       800    // sem notícia do outro lado: volta a OCIOSO (ms)
#define TIMEOUT_LINK         3000   // sem pacotes: link perdido (ms)
#define INTERVALO_STATS      5000   // estatísticas no Serial (ms)

// 1 = mostra no Serial os detalhes da leitura da bateria
#define DEBUG_BATERIA 0

// ============================================================
// ESTRUTURA DE DADOS DO ESP-NOW
// ============================================================

enum TipoPacote : uint8_t
{
  PKT_PING   = 1,   // pergunta: "está aí?" + telemetria
  PKT_PONG   = 2,   // resposta do ping + telemetria
  PKT_ESTADO = 3    // mudança de estado do rádio (FALANDO, OCIOSO...)
};

enum EstadoRadio : uint8_t
{
  RADIO_OCIOSO    = 0,
  RADIO_FALANDO   = 1,   // TX
  RADIO_ESCUTANDO = 2    // RX
};

// packed: sem bytes de preenchimento, fica igual nas duas placas
typedef struct _attribute_((packed))
{
  uint16_t grupo;          // GRUPO_ID
  uint8_t  tipo;           // TipoPacote
  uint8_t  estado;         // EstadoRadio de quem enviou
  uint32_t seq;            // número sequencial do pacote
  uint32_t tempoEnvio;     // millis() do ping (o pong devolve igual, para medir RTT)
  float    tensaoBateria;  // telemetria: tensão
  uint8_t  bateria;        // telemetria: carga em %
  int8_t   rssiVisto;      // telemetria: RSSI com que o remetente me escuta
} Pacote;                  // 18 bytes (limite do ESP-NOW: 250)

// O callback de recebimento só copia o pacote para esta fila;
// o processamento acontece no loop (callback precisa ser rápido)
typedef struct
{
  Pacote  dados;
  uint8_t mac[6];
  int8_t  rssi;
} PacoteRecebido;

QueueHandle_t filaRx;

// ============================================================
// VARIÁVEIS DO RÁDIO
// ============================================================

const uint8_t MAC_BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t macLocal[6];
String  macTexto = "";

uint8_t macPar[6];
bool    pareado = false;

volatile uint32_t enviosOk = 0;
volatile uint32_t enviosFalha = 0;

uint32_t seqEnvio = 0;
uint32_t pingsEnviados = 0;
uint32_t pongsRecebidos = 0;

unsigned long ultimoPacoteRecebido = 0;
bool  linkAtivo = false;
float rssiFiltrado = -100;
int   linkPorcentagem = 0;
int   rttMs = -1;

// Telemetria recebida do outro lado
float tensaoPar = 0;
int   bateriaPar = 0;
int   rssiVistoPeloPar = 0;

// Estados TX/RX
EstadoRadio estadoRadio = RADIO_OCIOSO;
EstadoRadio estadoRemoto = RADIO_OCIOSO;
unsigned long ultimoEstadoRemoto = 0;
unsigned long ultimoHeartbeat = 0;
bool canalOcupado = false;   // apertou o PTT mas o outro lado está falando

// ============================================================
// OLED
// ============================================================

SSD1306Wire display(0x3C, 5, 4);

// ============================================================
// ADC DA BATERIA
// ============================================================

#define BATTERY_PIN 34

// Resistores do divisor
#define R1 100000.0
#define R2 100000.0

// Tensão de referência aproximada do ADC do ESP32
#define ADC_REFERENCE 3.3

// ADC do ESP32
#define ADC_MAX 4095.0

float tensaoBateria = 0;
int   porcentagemBateria = 0;

// ============================================================
// BOTÃO PTT
// ============================================================

// GPIO26: uso apenas digital (é ADC2, que não funciona com Wi-Fi ligado)
#define BOTAO_PTT 26

bool pttPressionado = false;         // true enquanto o botão está pressionado
bool estadoEstavelBotao = HIGH;      // último estado confirmado pelo debounce
bool ultimaLeituraBotao = HIGH;      // última leitura bruta do pino

unsigned long ultimoDebounce = 0;
const unsigned long debounceDelay = 50;

// ============================================================
// UTILITÁRIOS
// ============================================================

String macParaTexto(const uint8_t *mac)
{
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

const char* nomeEstado(EstadoRadio e)
{
  switch (e)
  {
    case RADIO_FALANDO:   return "FALANDO";
    case RADIO_ESCUTANDO: return "ESCUTANDO";
    default:              return "OCIOSO";
  }
}

// ============================================================
// RSSI NO CORE 2.x (IDF 4)
// No core 3.x o RSSI vem direto no callback de recebimento.
// No core 2.x ele é capturado em modo promíscuo.
// ============================================================

#if ESP_IDF_VERSION_MAJOR < 5
volatile int8_t rssiPromiscuo = -100;

void callbackPromiscuo(void *buf, wifi_promiscuous_pkt_type_t tipo)
{
  if (tipo != WIFI_PKT_MGMT)
    return;

  const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;

  // 0xD0 = quadro de ação, que é o tipo usado pelo ESP-NOW
  if (pkt->payload[0] != 0xD0)
    return;

  rssiPromiscuo = pkt->rx_ctrl.rssi;
}
#endif

// ============================================================
// CALLBACK DE ENVIO
// Para unicast, SUCCESS significa que o outro ESP confirmou (ACK)
// ============================================================

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void aoEnviar(const wifi_tx_info_t *info, esp_now_send_status_t status)
#else
void aoEnviar(const uint8_t *mac, esp_now_send_status_t status)
#endif
{
  if (status == ESP_NOW_SEND_SUCCESS)
    enviosOk++;
  else
    enviosFalha++;
}

// ============================================================
// CALLBACK DE RECEBIMENTO
// ============================================================

void enfileirarPacote(const uint8_t *mac, const uint8_t *dados, int tamanho, int8_t rssi)
{
  if (tamanho != sizeof(Pacote))
    return;

  PacoteRecebido r;
  memcpy(&r.dados, dados, sizeof(Pacote));

  // Ignora pacotes de outros projetos
  if (r.dados.grupo != GRUPO_ID)
    return;

  memcpy(r.mac, mac, 6);
  r.rssi = rssi;

  xQueueSend(filaRx, &r, 0);
}

#if ESP_IDF_VERSION_MAJOR >= 5
void aoReceber(const esp_now_recv_info_t *info, const uint8_t *dados, int tamanho)
{
  enfileirarPacote(info->src_addr, dados, tamanho, info->rx_ctrl->rssi);
}
#else
void aoReceber(const uint8_t *mac, const uint8_t *dados, int tamanho)
{
  enfileirarPacote(mac, dados, tamanho, rssiPromiscuo);
}
#endif

// ============================================================
// PEERS E ENVIO
// ============================================================

bool adicionarPeer(const uint8_t *mac)
{
  if (esp_now_is_peer_exist(mac))
    return true;

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = CANAL_ESPNOW;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  return esp_now_add_peer(&peer) == ESP_OK;
}

void enviarPacote(uint8_t tipo, uint32_t tempoEnvio)
{
  Pacote p;

  p.grupo = GRUPO_ID;
  p.tipo = tipo;
  p.estado = estadoRadio;
  p.seq = ++seqEnvio;
  p.tempoEnvio = tempoEnvio;
  p.tensaoBateria = tensaoBateria;
  p.bateria = porcentagemBateria;
  p.rssiVisto = (int8_t)round(rssiFiltrado);

  // Antes de parear: broadcast. Depois: só para o par.
  const uint8_t *destino = pareado ? macPar : MAC_BROADCAST;

  if (esp_now_send(destino, (uint8_t *)&p, sizeof(p)) != ESP_OK)
    enviosFalha++;
}

// ============================================================
// PROCESSA OS PACOTES RECEBIDOS (roda no loop)
// ============================================================

void processarPacotes()
{
  PacoteRecebido r;

  while (xQueueReceive(filaRx, &r, 0) == pdTRUE)
  {
    unsigned long agora = millis();

    // Ignora eco do próprio pacote
    if (memcmp(r.mac, macLocal, 6) == 0)
      continue;

    // Pareamento automático com a primeira placa do grupo
    if (!pareado)
    {
      if (!adicionarPeer(r.mac))
        continue;

      memcpy(macPar, r.mac, 6);
      pareado = true;

      Serial.print("[PAR] Pareado com ");
      Serial.println(macParaTexto(macPar));
    }
    else if (memcmp(r.mac, macPar, 6) != 0)
    {
      // Pacote de uma terceira placa: ignora
      continue;
    }

    // RSSI filtrado (reinicia o filtro se o link estava caído)
    if (!linkAtivo)
      rssiFiltrado = r.rssi;
    else
      rssiFiltrado = (rssiFiltrado * 0.7) + (r.rssi * 0.3);

    ultimoPacoteRecebido = agora;
    linkAtivo = true;

    // Telemetria do outro lado
    tensaoPar = r.dados.tensaoBateria;
    bateriaPar = r.dados.bateria;
    rssiVistoPeloPar = r.dados.rssiVisto;

    // Estado do outro lado (todo pacote carrega o estado)
    estadoRemoto = (EstadoRadio)r.dados.estado;
    ultimoEstadoRemoto = agora;

    switch (r.dados.tipo)
    {
      case PKT_PING:
        // Responde devolvendo o tempo do ping
        enviarPacote(PKT_PONG, r.dados.tempoEnvio);
        break;

      case PKT_PONG:
        rttMs = millis() - r.dados.tempoEnvio;
        pongsRecebidos++;

        Serial.print("[PONG] RTT ");
        Serial.print(rttMs);
        Serial.print(" ms | Par: ");
        Serial.print(tensaoPar, 2);
        Serial.print(" V ");
        Serial.print(bateriaPar);
        Serial.print("% | RSSI aqui: ");
        Serial.print(r.rssi);
        Serial.print(" dBm | RSSI la: ");
        Serial.print(rssiVistoPeloPar);
        Serial.print(" dBm | Estado par: ");
        Serial.println(nomeEstado(estadoRemoto));
        break;

      case PKT_ESTADO:
        // Só a atualização do estado acima já basta
        break;
    }
  }
}

// ============================================================
// SINCRONIZAÇÃO TX/RX (HALF-DUPLEX)
//
// Regras:
// 1. Só um fala por vez. Se o outro está FALANDO, apertar o PTT
//    não transmite: fica ESCUTANDO e mostra OCUPADO.
// 2. Se os dois apertarem quase juntos (os dois FALANDO),
//    ganha o MAC maior. O outro passa a ESCUTANDO.
// 3. Quem perdeu e continua segurando o botão assume a fala
//    assim que o outro soltar.
// 4. Enquanto FALANDO, o estado é reenviado a cada 200 ms.
//    Se o aviso de "soltou" se perder, o outro lado volta a
//    OCIOSO sozinho depois de 800 ms sem notícia.
// ============================================================

bool venceDesempate()
{
  return memcmp(macLocal, macPar, 6) > 0;
}

void atualizarEstadoRadio(unsigned long agora)
{
  bool remotoFalando = pareado
                    && estadoRemoto == RADIO_FALANDO
                    && (agora - ultimoEstadoRemoto < TIMEOUT_ESTADO);

  EstadoRadio novo;

  if (pttPressionado)
  {
    if (!remotoFalando)
      novo = RADIO_FALANDO;
    else if (estadoRadio == RADIO_FALANDO && venceDesempate())
      novo = RADIO_FALANDO;      // colisão: eu ganhei
    else
      novo = RADIO_ESCUTANDO;    // canal ocupado ou perdi a colisão
  }
  else
  {
    novo = remotoFalando ? RADIO_ESCUTANDO : RADIO_OCIOSO;
  }

  canalOcupado = pttPressionado && (novo == RADIO_ESCUTANDO);

  if (novo != estadoRadio)
  {
    if (estadoRadio == RADIO_FALANDO && novo == RADIO_ESCUTANDO)
      Serial.println("[COLISAO] Os dois falaram juntos, perdi o desempate");

    estadoRadio = novo;

    Serial.print("[ESTADO] ");
    Serial.println(nomeEstado(estadoRadio));

    // Avisa o outro lado na hora
    enviarPacote(PKT_ESTADO, millis());
    ultimoHeartbeat = agora;
  }

  // Heartbeat enquanto transmite
  if (estadoRadio == RADIO_FALANDO
      && agora - ultimoHeartbeat >= INTERVALO_HEARTBEAT)
  {
    ultimoHeartbeat = agora;
    enviarPacote(PKT_ESTADO, millis());
  }
}

// ============================================================
// FUNÇÃO PARA LER A TENSÃO DA BATERIA
// ============================================================

float lerBateria()
{
  // Faz várias leituras para diminuir ruído
  long soma = 0;

  for (int i = 0; i < 20; i++)
  {
    soma += analogRead(BATTERY_PIN);
    delay(2);
  }

  float adcAtual = soma / 20.0;
  static float adcFiltrado = 0;
  adcFiltrado = (adcFiltrado * 0.9) + (adcAtual * 0.1);
  float adc = adcFiltrado;

  // Converte ADC para tensão no GPIO34
  float tensaoADC = (adc / ADC_MAX) * ADC_REFERENCE;

  // Corrige o divisor 100k / 100k
  float tensaoMedida = tensaoADC * 2.18;

#if DEBUG_BATERIA
  Serial.print("ADC medio: ");
  Serial.println(adc);

  Serial.print("Tensão ADC: ");
  Serial.println(tensaoADC, 3);

  Serial.print("Tensão bateria calculada: ");
  Serial.println(tensaoMedida, 3);
#endif

  return tensaoMedida;
}

// ============================================================
// CONVERTE TENSÃO EM PORCENTAGEM
// ============================================================

int calcularPorcentagem(float tensao)
{
  int porcentagem;

  if (tensao >= 3.20)
  {
    porcentagem = 100;
  }
  else if (tensao >= 3.15)
  {
    porcentagem = 80 + (int)((tensao - 3.15) * 400);
  }
  else if (tensao >= 3.10)
  {
    porcentagem = 60 + (int)((tensao - 3.10) * 400);
  }
  else if (tensao >= 3.05)
  {
    porcentagem = 40 + (int)((tensao - 3.05) * 400);
  }
  else if (tensao >= 3.00)
  {
    porcentagem = 20 + (int)((tensao - 3.00) * 400);
  }
  else if (tensao >= 2.95)
  {
    porcentagem = (int)((tensao - 2.95) * 400);
  }
  else
  {
    porcentagem = 0;
  }

  // Limites de segurança
  if (porcentagem > 100)
    porcentagem = 100;

  if (porcentagem < 0)
    porcentagem = 0;

  return porcentagem;
}

// ============================================================
// CONVERTE RSSI EM PORCENTAGEM
// -100 dBm ou menos = 0%
// -50 dBm ou mais   = 100%
// Entre os dois: linear (2% por dBm)
// ============================================================

int calcularPorcentagemRSSI(float rssi)
{
  if (rssi <= -100)
    return 0;

  if (rssi >= -50)
    return 100;

  return (int)(2 * (rssi + 100));
}

// ============================================================
// DESENHA ÍCONE DA BATERIA
// ============================================================

void desenharBateria(int porcentagem)
{
  // Corpo da bateria
  int x = 90;
  int y = 1;
  int largura = 34;
  int altura = 11;

  display.drawRect(x, y, largura, altura);

  // Terminal da bateria
  display.fillRect(x + largura, y + 3, 3, 5);

  // Calcula preenchimento
  int larguraCarga = map(porcentagem, 0, 100, 0, largura - 4);

  if (larguraCarga > 0)
  {
    display.fillRect(x + 2, y + 2, larguraCarga, altura - 4);
  }
}

// ============================================================
// DESENHA BARRA CONTÍNUA DO SINAL (RSSI DO LINK ESP-NOW)
// ============================================================

void desenharBarraSinal(int porcentagem)
{
  // Rótulo
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 12, "LINK");

  // Moldura da barra
  int x = 28;
  int y = 15;
  int largura = 70;
  int altura = 8;

  display.drawRect(x, y, largura, altura);

  // Preenchimento proporcional
  int larguraSinal = map(porcentagem, 0, 100, 0, largura - 4);

  if (larguraSinal > 0)
  {
    display.fillRect(x + 2, y + 2, larguraSinal, altura - 4);
  }

  // Porcentagem alinhada à direita
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(127, 12, String(porcentagem) + "%");
  display.setTextAlignment(TEXT_ALIGN_LEFT);
}

// ============================================================
// DESENHA ÍCONE DO MICROFONE
// Corpo preenchido = transmitindo
// ============================================================

void desenharMicrofone(bool transmitindo)
{
  int x = 111;
  int y = 46;

  //CORPO MICROFONE
  if (transmitindo)
    display.fillRect(x, y, 8, 12);
  else
    display.drawRect(x, y, 8, 12);

  //LATERAIS
  display.drawLine(x - 3, y + 6, x - 3, y + 10);
  display.drawLine(x + 10, y + 6, x + 10, y + 10);

  //LATERAIS
  display.drawLine(x - 3, y + 10, x, y + 14);
  display.drawLine(x + 10, y + 10, x + 7, y + 14);
  display.drawLine(x, y + 14, x + 7, y + 14);

  //HASTE
  display.drawLine(x + 3, y + 14, x + 3, y + 17);

  //BASE
  display.drawLine(x, y + 17, x + 6, y + 17);
}

// ============================================================
// GERA NÍVEL DE ÁUDIO SIMULADO (sem microfone ainda)
// ============================================================

float gerarNivelSimulado()
{
  float tempo = millis() / 1000.0;

  //VARIAÇÃO SUAVE DO VOLUME
  float nivel = 0.10
              + 0.48 * (0.5 + 0.5 * sin(tempo * 2.8))
              + 0.20 * (0.5 + 0.5 * sin(tempo * 6.1));

  // Picos ocasionais para simular voz
  if (random(100) < 12)
  {
    nivel += random(15, 36) / 100.0;
  }

  return constrain(nivel, 0.0, 1.0);
}

// ============================================================
// DESENHA O VU-METER NO OLED (compacto, ao lado do estado)
// nivel varia de 0.0 a 1.0
// ============================================================

void desenharVUMeter(float nivel)
{
  const int xInicial = 66;
  const int yInicial = 52;
  const int larguraBarra = 4;
  const int espaco = 2;
  const int quantidade = 6;
  const int alturaMaxima = 11;

  int barrasAtivas = round(nivel * quantidade);

  for (int i = 0; i < quantidade; i++)
  {
    int x = xInicial + i * (larguraBarra + espaco);
    int altura = 3 + (i * (alturaMaxima - 3)) / (quantidade - 1);
    int y = yInicial + alturaMaxima - altura;

    if (i < barrasAtivas)
      display.fillRect(x, y, larguraBarra, altura);
    else
      display.drawRect(x, y, larguraBarra, altura);
  }
}

// ============================================================
// LÊ O BOTÃO PTT COM DEBOUNCE
// Pressionado = quer falar | Solto = para
// ============================================================

void verificarBotaoPTT(unsigned long agora)
{
  bool leituraBotao = digitalRead(BOTAO_PTT);

  // Se a leitura mudou, reinicia a contagem do debounce
  if (leituraBotao != ultimaLeituraBotao)
  {
    ultimoDebounce = agora;
    ultimaLeituraBotao = leituraBotao;
  }

  // Leitura ficou estável por mais de 50 ms
  if ((agora - ultimoDebounce) > debounceDelay)
  {
    if (leituraBotao != estadoEstavelBotao)
    {
      estadoEstavelBotao = leituraBotao;

      // LOW = pressionado (pull-up interno)
      pttPressionado = (estadoEstavelBotao == LOW);

      Serial.print("PTT: ");
      Serial.println(pttPressionado ? "PRESSIONADO" : "SOLTO");
    }
  }
}

// ============================================================
// TELA
// ============================================================

void desenharTela()
{
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);

  // Linha 1: bateria local
  display.drawString(
    0, 0,
    String(tensaoBateria, 2) + " V  " + String(porcentagemBateria) + "%"
  );
  desenharBateria(porcentagemBateria);

  // Linha 2: sinal do link ESP-NOW
  desenharBarraSinal(linkPorcentagem);

  // Linha 3: telemetria do par
  if (!pareado)
  {
    display.drawString(0, 24, "PROCURANDO PAR...");
  }
  else if (!linkAtivo)
  {
    display.drawString(0, 24, "PAR PERDIDO");
  }
  else
  {
    String rtt = (rttMs >= 0) ? String(rttMs) + "ms" : "--ms";

    display.drawString(
      0, 24,
      "PAR " + String(tensaoPar, 2) + "V " + String(bateriaPar) + "% " + rtt
    );
  }

  // Linha 4: MAC desta placa
  display.drawString(0, 36, macTexto);

  // Linha 5: estado do rádio (áudio simulado)
  switch (estadoRadio)
  {
    case RADIO_FALANDO:
      display.drawString(0, 50, "FALANDO");
      desenharVUMeter(gerarNivelSimulado());
      break;

    case RADIO_ESCUTANDO:
      display.drawString(0, 50, canalOcupado ? "OCUPADO" : "ESCUTANDO");
      desenharVUMeter(gerarNivelSimulado());
      break;

    default:
      display.drawString(0, 50, "SEGURE P/ FALAR");
      break;
  }

  desenharMicrofone(estadoRadio == RADIO_FALANDO);

  display.display();
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);
  delay(200);

  // Inicializa OLED
  display.init();

  // Se sua tela ficar de cabeça para baixo,
  // retire o comentário da próxima linha:
  //
  // display.flipScreenVertically();

  display.clear();
  display.setFont(ArialMT_Plain_10);
  display.drawString(0, 0, "Iniciando ESP-NOW...");
  display.display();

  // Configura ADC
  pinMode(BATTERY_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_PIN, ADC_11db);

  // Configura botão PTT com pull-up interno
  pinMode(BOTAO_PTT, INPUT_PULLUP);

  // Fila de pacotes recebidos
  filaRx = xQueueCreate(16, sizeof(PacoteRecebido));

  // ==========================================================
  // WIFI EM MODO ESTAÇÃO, SEM ROTEADOR, CANAL FIXO
  // ==========================================================

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(CANAL_ESPNOW, WIFI_SECOND_CHAN_NONE);

#if ESP_IDF_VERSION_MAJOR < 5
  // Core 2.x: promíscuo fica ligado para capturar o RSSI
  esp_wifi_set_promiscuous_rx_cb(callbackPromiscuo);
#else
  esp_wifi_set_promiscuous(false);
#endif

  // MAC desta placa
  esp_wifi_get_mac(WIFI_IF_STA, macLocal);
  macTexto = macParaTexto(macLocal);

  Serial.println();
  Serial.println("==============================");
  Serial.print("MAC desta placa: ");
  Serial.println(macTexto);
  Serial.print("Canal ESP-NOW: ");
  Serial.println(CANAL_ESPNOW);
  Serial.println("==============================");

  // ==========================================================
  // ESP-NOW
  // ==========================================================

  if (esp_now_init() != ESP_OK)
  {
    Serial.println("ERRO: falha ao iniciar ESP-NOW. Reiniciando...");

    display.clear();
    display.drawString(0, 0, "ERRO ESP-NOW");
    display.display();

    delay(2000);
    ESP.restart();
  }

  esp_now_register_send_cb(aoEnviar);
  esp_now_register_recv_cb(aoReceber);

  // Peer de broadcast para encontrar a outra placa
  adicionarPeer(MAC_BROADCAST);

  Serial.println("ESP-NOW pronto. Procurando par...");
}

// ============================================================
// LOOP
// ============================================================

void loop()
{
  static unsigned long ultimaBateria = 0;
  static unsigned long ultimaTela = 0;
  static unsigned long ultimoPing = 0;
  static unsigned long ultimaStats = 0;

  unsigned long agora = millis();

  // Entradas
  verificarBotaoPTT(agora);
  processarPacotes();

  // Situação do link
  linkAtivo = pareado && (agora - ultimoPacoteRecebido < TIMEOUT_LINK);
  linkPorcentagem = linkAtivo ? calcularPorcentagemRSSI(rssiFiltrado) : 0;

  // Sincronização TX/RX
  atualizarEstadoRadio(agora);

  // Atualiza bateria a cada 500 ms
  if (agora - ultimaBateria >= 500)
  {
    ultimaBateria = agora;

    tensaoBateria = lerBateria();
    porcentagemBateria = calcularPorcentagem(tensaoBateria);
  }

  // Ping + telemetria a cada 1000 ms
  if (agora - ultimoPing >= INTERVALO_PING)
  {
    ultimoPing = agora;

    enviarPacote(PKT_PING, millis());

    if (pareado)
      pingsEnviados++;
  }

  // Estatísticas no Serial a cada 5 s
  if (agora - ultimaStats >= INTERVALO_STATS)
  {
    ultimaStats = agora;

    int perda = 0;
    if (pingsEnviados > 0)
      perda = 100 - (int)((pongsRecebidos * 100) / pingsEnviados);

    Serial.print("[STATS] Bateria: ");
    Serial.print(tensaoBateria, 2);
    Serial.print(" V ");
    Serial.print(porcentagemBateria);
    Serial.print("% | Envios OK: ");
    Serial.print(enviosOk);
    Serial.print(" | Falhas: ");
    Serial.print(enviosFalha);
    Serial.print(" | Pings: ");
    Serial.print(pingsEnviados);
    Serial.print(" | Pongs: ");
    Serial.print(pongsRecebidos);
    Serial.print(" | Perda: ");
    Serial.print(perda);
    Serial.print("% | Link: ");
    Serial.print(linkPorcentagem);
    Serial.println("%");
  }

  // Redesenha a tela a cada 50 ms
  if (agora - ultimaTela >= 50)
  {
    ultimaTela = agora;
    desenharTela();
  }
}
