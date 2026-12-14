#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// ============================================================
// CONFIGURACAO DO HARDWARE
// ============================================================

// Comunicacao I2C do OLED:
// SDA (GPIO 5) transporta os dados e SCL (GPIO 4) fornece o clock.
// O endereco 0x3C identifica o controlador OLED no barramento I2C.
// Wire.begin(5, 4), no setup(), inicializa o barramento nesses pinos.
Adafruit_SSD1306 display(128, 64, &Wire, -1);

#define OLED_ADDR 0x3C
#define POT_PIN 34
#define PINO_PTT 25       // Botao entre GPIO 25 e GND
#define R1 100000.0f
#define R2 100000.0f
#define NUM_LEITURAS 16   // Media movel de 16 amostras

// Em CADA ESP32, coloque aqui o MAC DA OUTRA placa.
// Neste arquivo foi mantido o MAC que estava no codigo enviado.
// Na segunda placa, substitua pelo MAC local desta primeira placa.
uint8_t macDoOutroESP[] = {0x84, 0xCC, 0xA8, 0x5D, 0x42, 0x44};
uint8_t macLocal[6] = {0};

// ============================================================
// PROTOCOLO ESP-NOW
// ============================================================

// Tipos de pacote:
// 'S' = STATUS/telemetria, solicitacao PTT e indicacao de TX ativo.
// 'P' = PING de teste de conectividade.
// 'O' = PONG, resposta ao PING recebido.
// 'A' = ACK, confirmacao de recebimento de um pacote STATUS.
//
// Cada tentativa recebe identificador/tentativa para rejeitar respostas atrasadas.
// Assim, um PONG atrasado de uma tentativa anterior nao e confundido
// com a tentativa atual.
// Grave este mesmo firmware nas DUAS placas ESP32.
struct __attribute__((packed)) PacoteESPNow {
  char tipo;
  uint8_t ptt;                 // 1 = PTT solicitado (botao pressionado e nao bloqueado)
  uint8_t txAtivo;             // 1 = este ESP32 ja esta ocupando o canal
  float tensaoBateria;
  int32_t valorADC;
  uint32_t numeroPacote;
  uint8_t tentativa;
};

// O callback copia o pacote e o RSSI para a fila. O processamento
// acontece no loop principal, fora da tarefa de recepcao do Wi-Fi.
struct MensagemRecebida {
  PacoteESPNow pacote;
  int8_t rssi;
};

QueueHandle_t filaRecepcao = nullptr;

uint32_t contadorStatus = 0;
uint32_t contadorPing = 0;

const unsigned long INTERVALO_STATUS_MS = 100;
const unsigned long TIMEOUT_ACK_STATUS_MS = 80;
const uint8_t MAX_TENTATIVAS_STATUS = 4;
const unsigned long INTERVALO_REPETICAO_STATUS_MS = 25;
const unsigned long INTERVALO_PING_MS = 1500;
const unsigned long TIMEOUT_PING_MS = 450;
const unsigned long INTERVALO_REPETICAO_PING_MS = 120;
const uint8_t MAX_TENTATIVAS_PING = 4;
const unsigned long TEMPO_CONEXAO_MS = 3000;
const unsigned long TEMPO_STATUS_REMOTO_MS = 700;

// Janela para os dois ESP32 anunciarem a solicitacao antes da arbitragem.
// Como STATUS usa ACK, a janela cobre varios ciclos normais de atualizacao.
// Em uma disputa simultanea, o MAC numericamente menor tem prioridade.
const unsigned long TEMPO_ARBITRAGEM_PTT_MS = 400;

bool espNowPronto = false;

// Controle de STATUS com ACK e retransmissao (ate quatro tentativas).
PacoteESPNow pacoteStatusAtual = {};
bool statusAtivo = false;
bool statusAguardandoACK = false;
uint8_t tentativasStatus = 0;
uint32_t sequenciaStatusEsperada = 0;
unsigned long instanteEnvioStatus = 0;
unsigned long proximaTentativaStatus = 0;
unsigned long ultimoInicioStatus = 0;
uint32_t statusConfirmados = 0;
uint32_t statusSemACK = 0;

bool estadoPTTRemoto = false;
bool estadoTXRemoto = false;  // informa que o outro ESP32 ja conquistou o canal
bool recebeuStatusRemoto = false;
uint32_t ultimaSequenciaStatusRemota = 0;
unsigned long ultimoPacoteRecebido = 0;
unsigned long ultimoStatusRecebido = 0;
int rssiRecebido = -100;

// Controle do teste automatico PING/PONG.
bool pingAtivo = false;
bool aguardandoPong = false;
uint8_t tentativasPing = 0;
uint32_t sequenciaPingEsperada = 0;
unsigned long instanteEnvioPing = 0;
unsigned long proximaTentativaPing = 0;
unsigned long ultimoInicioPing = 0;
uint32_t pingsSemResposta = 0;

// Estatisticas de RTT (tempo de ida e volta), em milissegundos.
uint32_t ultimoRTT = 0;
uint32_t menorRTT = UINT32_MAX;
uint32_t maiorRTT = 0;
uint64_t somaRTT = 0;
uint32_t quantidadeRTT = 0;

// ============================================================
// PTT: INTERRUPCAO + DEBOUNCE NO LOOP
// ============================================================

// A ISR somente registra o instante da ultima borda do botao.
// O debounce e a atualizacao do estado acontecem no loop principal.
volatile uint32_t ultimaInterrupcaoPTTUs = 0;
uint32_t ultimaInterrupcaoProcessadaUs = 0;
bool debouncePTTPendente = false;

bool estadoPTT = false;          // true = botao fisicamente pressionado
bool pttBloqueadoAteSoltar = false; // so libera depois de soltar o botao
bool canalConcedidoLocal = false; // mantem a posse do canal ate soltar o PTT
bool leituraEstavelPTT = HIGH;
unsigned long inicioSolicitacaoPTT = 0;
const uint32_t TEMPO_DEBOUNCE_PTT_US = 35000; // 35 ms

bool obterPTTRemoto();
bool obterTXRemoto();

void IRAM_ATTR isrBotaoPTT() {
  ultimaInterrupcaoPTTUs = micros();
}

void verificarBotaoPTT() {
  uint32_t instanteInterrupcao;

  // Copia atomica do instante gravado pela interrupcao.
  noInterrupts();
  instanteInterrupcao = ultimaInterrupcaoPTTUs;
  interrupts();

  if (instanteInterrupcao != ultimaInterrupcaoProcessadaUs) {
    ultimaInterrupcaoProcessadaUs = instanteInterrupcao;
    debouncePTTPendente = true;
  }

  if (!debouncePTTPendente) return;

  // Espera 35 ms desde a ultima borda para eliminar repiques mecanicos.
  if ((uint32_t)(micros() - ultimaInterrupcaoProcessadaUs) < TEMPO_DEBOUNCE_PTT_US) {
    return;
  }

  debouncePTTPendente = false;
  bool leituraAtual = digitalRead(PINO_PTT);

  if (leituraAtual != leituraEstavelPTT) {
    leituraEstavelPTT = leituraAtual;
    estadoPTT = (leituraEstavelPTT == LOW);

    if (estadoPTT) {
      inicioSolicitacaoPTT = millis();
      canalConcedidoLocal = false;

      // Se o outro ESP32 ja estiver transmitindo, este PTT fica bloqueado
      // ate o usuario soltar fisicamente o botao. Nao ha TX automatico depois.
      pttBloqueadoAteSoltar = obterTXRemoto();

      if (pttBloqueadoAteSoltar) {
        Serial.println("PTT IGNORADO: o outro ESP32 esta falando. Solte e pressione novamente.");
      } else {
        Serial.println("PTT solicitado: aguardando arbitragem do canal");
      }
    } else {
      // A posse do canal e o bloqueio so terminam com a liberacao fisica do PTT.
      canalConcedidoLocal = false;
      pttBloqueadoAteSoltar = false;
      Serial.println("PTT liberado: botao solto");
    }
  }
}

// ============================================================
// BATERIA: ADC + MEDIA MOVEL
// ============================================================

float leiturasBateria[NUM_LEITURAS];
float somaLeituras = 0.0f;
int indiceLeitura = 0;
bool filtroInicializado = false;

float lerTensaoBateria() {
  float tensaoADC = analogReadMilliVolts(POT_PIN) / 1000.0f;
  float tensao = tensaoADC * ((R1 + R2) / R2);

  if (!filtroInicializado) {
    for (int i = 0; i < NUM_LEITURAS; i++) {
      leiturasBateria[i] = tensao;
    }
    somaLeituras = tensao * NUM_LEITURAS;
    filtroInicializado = true;
  }

  somaLeituras -= leiturasBateria[indiceLeitura];
  leiturasBateria[indiceLeitura] = tensao;
  somaLeituras += tensao;
  indiceLeitura = (indiceLeitura + 1) % NUM_LEITURAS;

  return somaLeituras / NUM_LEITURAS;
}

// ============================================================
// CONEXAO, RSSI E ARBITRAGEM TX/RX
// ============================================================

bool estaConectado() {
  return ultimoPacoteRecebido != 0 &&
         (millis() - ultimoPacoteRecebido <= TEMPO_CONEXAO_MS);
}

bool obterPTTRemoto() {
  // Um PTT remoto antigo deixa de valer se os STATUS pararem de chegar.
  return estadoPTTRemoto && ultimoStatusRecebido != 0 &&
         (millis() - ultimoStatusRecebido <= TEMPO_STATUS_REMOTO_MS);
}

bool obterTXRemoto() {
  // O bloqueio so considera TX remoto enquanto os STATUS continuam chegando.
  return estadoTXRemoto && ultimoStatusRecebido != 0 &&
         (millis() - ultimoStatusRecebido <= TEMPO_STATUS_REMOTO_MS);
}

// Desempate deterministico: o MAC numericamente menor tem prioridade.
// Os dois aparelhos chegam ao mesmo resultado se usarem os MACs corretos.
bool localTemPrioridade() {
  for (int i = 0; i < 6; i++) {
    if (macLocal[i] < macDoOutroESP[i]) return true;
    if (macLocal[i] > macDoOutroESP[i]) return false;
  }
  return false; // MACs iguais indicam configuracao incorreta.
}

bool estaFalandoLocal() {
  if (!estadoPTT || pttBloqueadoAteSoltar) return false;

  // Depois de conquistar o canal, este ESP32 o mantem ate o usuario soltar
  // o PTT. Uma nova solicitacao remota nao interrompe uma fala ja iniciada.
  if (canalConcedidoLocal) return true;

  // Se o outro ESP32 ja anunciou TX ativo, ele e o dono atual do canal.
  // O pedido local fica bloqueado ate o botao ser solto.
  if (obterTXRemoto()) {
    pttBloqueadoAteSoltar = true;
    return false;
  }

  // Decisao segura: nao concede TX se ainda nao existe STATUS recente do par.
  // Isso evita mostrar FALANDO quando a outra placa nao esta validada/conectada.
  if (!recebeuStatusRemoto || ultimoStatusRecebido == 0 ||
      (millis() - ultimoStatusRecebido > TEMPO_STATUS_REMOTO_MS)) {
    return false;
  }

  // Aguarda varios ciclos de STATUS/ACK para a outra placa anunciar o pedido.
  if (millis() - inicioSolicitacaoPTT < TEMPO_ARBITRAGEM_PTT_MS) {
    return false;
  }

  bool remotoSolicitou = obterPTTRemoto();
  if (remotoSolicitou && !localTemPrioridade()) {
    // Perdeu a disputa. Exige soltar e pressionar novamente, mesmo que o
    // outro lado libere o canal enquanto este botao continua pressionado.
    pttBloqueadoAteSoltar = true;
    return false;
  }

  // Concede e trava a posse local. A prioridade MAC so e usada na disputa;
  // depois da concessao, o outro lado nao pode interromper esta transmissao.
  canalConcedidoLocal = true;
  return true;
}

bool estaEscutandoRemoto() {
  // ESCUTANDO aparece quando o outro ESP32 anunciou TX ativo e o PTT local
  // esta solto. Se o usuario local pressionar, a tela passa a mostrar AGUARDE.
  return !estadoPTT && obterTXRemoto();
}

bool aguardandoArbitragemPTT() {
  // Se o usuario mantem o PTT pressionado, mas nao conquistou o canal,
  // mostra AGUARDE. O botao precisa ser solto para liberar um pedido bloqueado.
  return estadoPTT && !estaFalandoLocal();
}

// ============================================================
// CALLBACK DE RECEBIMENTO ESP-NOW
// ============================================================

void OnDataRecv(const esp_now_recv_info_t *info,
                const uint8_t *incomingData,
                int len) {
  if (info == nullptr || info->src_addr == nullptr || incomingData == nullptr) return;
  if (memcmp(info->src_addr, macDoOutroESP, 6) != 0) return;
  if (len != (int)sizeof(PacoteESPNow)) return;
  if (filaRecepcao == nullptr) return;

  MensagemRecebida mensagem = {};
  memcpy(&mensagem.pacote, incomingData, sizeof(PacoteESPNow));

  if (mensagem.pacote.tipo != 'S' &&
      mensagem.pacote.tipo != 'P' &&
      mensagem.pacote.tipo != 'O' &&
      mensagem.pacote.tipo != 'A') {
    return;
  }

  if (mensagem.pacote.tipo == 'S' &&
      (mensagem.pacote.ptt > 1 || mensagem.pacote.txAtivo > 1)) return;

  mensagem.rssi = -100;
  if (info->rx_ctrl != nullptr) {
    mensagem.rssi = (int8_t)info->rx_ctrl->rssi;
  }

  // Nao faz processamento demorado nem envia resposta dentro do callback.
  // Se a fila estiver cheia, o pacote e descartado e o PING pode ser repetido.
  xQueueSend(filaRecepcao, &mensagem, 0);
}

// ============================================================
// ENVIO DE PACOTES ESP-NOW
// ============================================================

void enviarTentativaStatus() {
  tentativasStatus++;
  pacoteStatusAtual.tentativa = tentativasStatus;
  sequenciaStatusEsperada = pacoteStatusAtual.numeroPacote;
  instanteEnvioStatus = millis();
  statusAguardandoACK = true;

  esp_err_t resultado = esp_now_send(
    macDoOutroESP,
    (const uint8_t *)&pacoteStatusAtual,
    sizeof(pacoteStatusAtual)
  );

  if (resultado != ESP_OK) {
    statusAguardandoACK = false;
    proximaTentativaStatus = millis() + INTERVALO_REPETICAO_STATUS_MS;
    Serial.printf("Falha ao solicitar STATUS (tentativa %u/%u): %d\n",
                  tentativasStatus, MAX_TENTATIVAS_STATUS, resultado);
  }
}

void atualizarStatus(float tensao, int valorADC) {
  if (!espNowPronto) return;

  unsigned long agora = millis();

  if (statusAtivo && statusAguardandoACK) {
    if (agora - instanteEnvioStatus < TIMEOUT_ACK_STATUS_MS) return;

    statusAguardandoACK = false;
    if (tentativasStatus >= MAX_TENTATIVAS_STATUS) {
      statusAtivo = false;
      tentativasStatus = 0;
      ultimoInicioStatus = agora;
      statusSemACK++;
      Serial.println("STATUS: sem ACK apos quatro tentativas.");
      return;
    }

    proximaTentativaStatus = agora + INTERVALO_REPETICAO_STATUS_MS;
  }

  if (statusAtivo && !statusAguardandoACK) {
    if (agora < proximaTentativaStatus) return;

    if (tentativasStatus >= MAX_TENTATIVAS_STATUS) {
      statusAtivo = false;
      tentativasStatus = 0;
      ultimoInicioStatus = agora;
      statusSemACK++;
      Serial.println("STATUS: limite de retransmissoes atingido.");
      return;
    }

    enviarTentativaStatus();
    return;
  }

  if (!statusAtivo && agora - ultimoInicioStatus >= INTERVALO_STATUS_MS) {
    pacoteStatusAtual = {};
    pacoteStatusAtual.tipo = 'S';
    // Calcula primeiro a concessao: estaFalandoLocal() pode bloquear um pedido
    // que perdeu a disputa. Depois disso, os dois campos saem coerentes.
    bool falandoLocalAgora = estaFalandoLocal();
    // Um PTT bloqueado nao anuncia solicitacao ao outro dispositivo.
    pacoteStatusAtual.ptt = (estadoPTT && !pttBloqueadoAteSoltar) ? 1 : 0;
    // Sinaliza explicitamente quem ja esta ocupando o canal.
    pacoteStatusAtual.txAtivo = falandoLocalAgora ? 1 : 0;
    pacoteStatusAtual.tensaoBateria = tensao;
    pacoteStatusAtual.valorADC = valorADC;
    pacoteStatusAtual.numeroPacote = ++contadorStatus;

    statusAtivo = true;
    tentativasStatus = 0;
    enviarTentativaStatus();
  }
}

void enviarAckStatus(uint32_t sequencia, uint8_t tentativa) {
  PacoteESPNow pacote = {};
  pacote.tipo = 'A';
  pacote.numeroPacote = sequencia;
  pacote.tentativa = tentativa;

  esp_err_t resultado = esp_now_send(
    macDoOutroESP,
    (const uint8_t *)&pacote,
    sizeof(pacote)
  );

  if (resultado != ESP_OK) {
    Serial.printf("Falha ao enviar ACK do STATUS: %d\n", resultado);
  }
}

void enviarPong(uint32_t sequencia, uint8_t tentativa) {
  PacoteESPNow pacote = {};
  pacote.tipo = 'O';
  pacote.numeroPacote = sequencia;
  pacote.tentativa = tentativa;

  esp_err_t resultado = esp_now_send(
    macDoOutroESP,
    (const uint8_t *)&pacote,
    sizeof(pacote)
  );

  if (resultado != ESP_OK) {
    Serial.printf("Falha ao responder PONG: %d\n", resultado);
  }
}

// Processa todas as mensagens recebidas no loop principal.
void processarFilaRecepcao() {
  if (filaRecepcao == nullptr) return;

  MensagemRecebida mensagem;
  while (xQueueReceive(filaRecepcao, &mensagem, 0) == pdTRUE) {
    unsigned long agora = millis();
    PacoteESPNow &pacote = mensagem.pacote;

    ultimoPacoteRecebido = agora;
    rssiRecebido = mensagem.rssi;

    if (pacote.tipo == 'S') {
      // Retransmissoes podem chegar fora de ordem. ACKamos todos os STATUS,
      // mas nunca deixamos um pacote antigo sobrescrever o estado mais novo.
      bool statusExpirou = ultimoStatusRecebido == 0 ||
        (agora - ultimoStatusRecebido > TEMPO_STATUS_REMOTO_MS);
      bool statusAtualOuMaisNovo = !recebeuStatusRemoto || statusExpirou ||
        ((int32_t)(pacote.numeroPacote - ultimaSequenciaStatusRemota) >= 0);

      if (statusAtualOuMaisNovo) {
        if (!recebeuStatusRemoto || pacote.numeroPacote != ultimaSequenciaStatusRemota) {
          ultimaSequenciaStatusRemota = pacote.numeroPacote;
          recebeuStatusRemoto = true;
        }

        estadoPTTRemoto = (pacote.ptt == 1);
        estadoTXRemoto = (pacote.txAtivo == 1);
        ultimoStatusRecebido = agora;

        // Se o outro lado ja confirmou TX antes da concessao local, bloqueia
        // ate a liberacao fisica. Uma fala local ja concedida nao e interrompida.
        if (estadoPTT && estadoTXRemoto && !canalConcedidoLocal &&
            !pttBloqueadoAteSoltar) {
          pttBloqueadoAteSoltar = true;
          Serial.println("PTT BLOQUEADO: o outro ESP32 ja esta transmitindo. Solte o botao.");
        }
      }

      // Mesmo STATUS duplicado/antigo recebe ACK para encerrar retransmissoes.
      enviarAckStatus(pacote.numeroPacote, pacote.tentativa);
    }
    else if (pacote.tipo == 'A') {
      if (statusAtivo && statusAguardandoACK &&
          pacote.numeroPacote == sequenciaStatusEsperada &&
          pacote.tentativa == tentativasStatus) {
        statusAtivo = false;
        statusAguardandoACK = false;
        tentativasStatus = 0;
        ultimoInicioStatus = agora;
        statusConfirmados++;
      }
    }
    else if (pacote.tipo == 'P') {
      // Resposta PONG correspondente ao identificador e a tentativa recebidos.
      enviarPong(pacote.numeroPacote, pacote.tentativa);
    }
    else if (pacote.tipo == 'O') {
      // Somente aceita a resposta da tentativa atualmente aguardada.
      if (pingAtivo && aguardandoPong &&
          pacote.numeroPacote == sequenciaPingEsperada &&
          pacote.tentativa == tentativasPing) {
        uint32_t rtt = agora - instanteEnvioPing;

        ultimoRTT = rtt;
        if (rtt < menorRTT) menorRTT = rtt;
        if (rtt > maiorRTT) maiorRTT = rtt;
        somaRTT += rtt;
        quantidadeRTT++;

        aguardandoPong = false;
        pingAtivo = false;
        tentativasPing = 0;
        ultimoInicioPing = agora;

        Serial.printf("PONG recebido: sequencia=%lu | RTT=%lu ms\n",
                      (unsigned long)pacote.numeroPacote,
                      (unsigned long)rtt);
      }
    }
  }
}

// ============================================================
// PING/PONG AUTOMATICO COM ATE QUATRO TENTATIVAS
// ============================================================

void encerrarPingSemResposta() {
  pingAtivo = false;
  aguardandoPong = false;
  tentativasPing = 0;
  ultimoInicioPing = millis();
  pingsSemResposta++;
  Serial.println("PING/PONG: sem resposta apos quatro tentativas.");
}

void enviarTentativaPing() {
  PacoteESPNow pacote = {};
  pacote.tipo = 'P';
  pacote.numeroPacote = ++contadorPing; // identificador unico por tentativa
  pacote.tentativa = tentativasPing + 1;

  tentativasPing++;
  sequenciaPingEsperada = pacote.numeroPacote;
  instanteEnvioPing = millis();
  aguardandoPong = true;

  esp_err_t resultado = esp_now_send(
    macDoOutroESP,
    (const uint8_t *)&pacote,
    sizeof(pacote)
  );

  if (resultado != ESP_OK) {
    aguardandoPong = false;
    proximaTentativaPing = millis() + INTERVALO_REPETICAO_PING_MS;
    Serial.printf("Falha ao solicitar PING (tentativa %u/%u): %d\n",
                  tentativasPing, MAX_TENTATIVAS_PING, resultado);
  } else {
    Serial.printf("PING enviado: sequencia=%lu | tentativa=%u/%u\n",
                  (unsigned long)pacote.numeroPacote,
                  tentativasPing, MAX_TENTATIVAS_PING);
  }
}

void atualizarPing() {
  if (!espNowPronto) return;

  unsigned long agora = millis();

  if (!pingAtivo) {
    if (agora - ultimoInicioPing >= INTERVALO_PING_MS) {
      pingAtivo = true;
      tentativasPing = 0;
      enviarTentativaPing();
    }
    return;
  }

  if (aguardandoPong) {
    if (agora - instanteEnvioPing < TIMEOUT_PING_MS) return;

    aguardandoPong = false;
    Serial.printf("Timeout do PONG na tentativa %u/%u\n",
                  tentativasPing, MAX_TENTATIVAS_PING);

    if (tentativasPing >= MAX_TENTATIVAS_PING) {
      encerrarPingSemResposta();
    } else {
      proximaTentativaPing = agora + INTERVALO_REPETICAO_PING_MS;
    }
    return;
  }

  if (agora < proximaTentativaPing) return;

  if (tentativasPing >= MAX_TENTATIVAS_PING) {
    encerrarPingSemResposta();
  } else {
    enviarTentativaPing();
  }
}

// ============================================================
// VU-METER SIMULADO (NAO HA CAPTURA DE AUDIO)
// ============================================================

int nivelVU = 0;
unsigned long ultimaAtualizacaoVU = 0;
const unsigned long INTERVALO_VU_MS = 80;

void atualizarVUMeter() {
  if (!estaFalandoLocal()) {
    nivelVU = 0;
    return;
  }

  if (millis() - ultimaAtualizacaoVU >= INTERVALO_VU_MS) {
    ultimaAtualizacaoVU = millis();
    float onda = (sin(millis() / 350.0f) + 1.0f) / 2.0f;
    nivelVU = (int)(onda * 8.0f);
  }
}

// ============================================================
// DESENHO DA INTERFACE OLED
// ============================================================

bool oledPronta = false;
const char DATA_EXIBICAO[] = "18/12/2026";

void desenharBateria(float tensao) {
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(79, 2);
  display.print(tensao, 2);
  display.print("V");
  display.drawRect(115, 2, 11, 8, SSD1306_WHITE);
  display.fillRect(126, 4, 2, 4, SSD1306_WHITE);

  float fracao = (tensao - 3.0f) / 1.2f;
  if (fracao < 0.0f) fracao = 0.0f;
  if (fracao > 1.0f) fracao = 1.0f;
  int largura = (int)(fracao * 7.0f + 0.5f);
  if (largura > 0) display.fillRect(117, 4, largura, 4, SSD1306_WHITE);
}

void desenharIconeSinal() {
  int barras = 0;

  if (estaConectado()) {
    if (rssiRecebido >= -50) barras = 4;
    else if (rssiRecebido >= -60) barras = 3;
    else if (rssiRecebido >= -70) barras = 2;
    else if (rssiRecebido >= -80) barras = 1;
  }

  for (int i = 0; i < 4; i++) {
    int altura = 3 + i * 2;
    int x = 2 + i * 3;
    if (i < barras) display.fillRect(x, 62 - altura, 2, altura, SSD1306_WHITE);
    else display.drawRect(x, 62 - altura, 2, altura, SSD1306_WHITE);
  }
}

void desenharIconeMicrofone() {
  // Icone simbolico riscado: nao existe microfone/captura de audio neste prototipo.
  display.drawRoundRect(46, 51, 6, 8, 2, SSD1306_WHITE);
  display.drawLine(44, 56, 44, 58, SSD1306_WHITE);
  display.drawLine(44, 58, 54, 58, SSD1306_WHITE);
  display.drawLine(49, 58, 49, 61, SSD1306_WHITE);
  display.drawLine(46, 61, 52, 61, SSD1306_WHITE);
  display.drawLine(43, 62, 55, 50, SSD1306_WHITE);
}

void desenharVUMeter() {
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(57, 52);
  display.print("VU SIM");

  // Oito barras compactas; indicacao apenas grafica, sem audio real.
  for (int i = 0; i < 8; i++) {
    int x = 95 + i * 4;
    int altura = 3 + i * 2;
    int y = 62 - altura;
    if (i < nivelVU) display.fillRect(x, y, 3, altura, SSD1306_WHITE);
    else display.drawRect(x, y, 3, altura, SSD1306_WHITE);
  }
}

void desenharTela(float tensao) {
  if (!oledPronta) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(2, 2);
  display.print(DATA_EXIBICAO);
  desenharBateria(tensao);
  display.drawLine(0, 13, 127, 13, SSD1306_WHITE);

  bool conectado = estaConectado();
  bool falandoLocal = estaFalandoLocal();
  bool escutando = estaEscutandoRemoto();
  bool aguardandoCanal = aguardandoArbitragemPTT();

  // Prioridade da tela:
  // 1) FALANDO: este ESP32 conquistou o canal.
  // 2) AGUARDE: PTT local esta pressionado, mas o canal pertence ao outro
  //    dispositivo ou a arbitragem ainda nao terminou.
  // 3) ESCUTANDO: o outro ESP32 esta transmitindo e o PTT local esta solto.
  // 4) OFF: nenhum dos dois esta transmitindo e o PTT local esta solto.
  const char *statusRadio;
  int xStatus;
  if (falandoLocal) {
    statusRadio = "FALANDO";
    xStatus = 22;
  } else if (aguardandoCanal) {
    statusRadio = "AGUARDE";
    xStatus = 34;
  } else if (escutando) {
    statusRadio = "ESCUTANDO";
    xStatus = 10;
  } else {
    statusRadio = "OFF";
    xStatus = 46;
  }

  display.setTextSize(2);
  display.setCursor(xStatus, 17);
  display.print(statusRadio);

  display.setTextSize(1);
  display.setCursor(17, 38);
  if (falandoLocal) display.print("PTT: PRESSIONADO");
  else if (aguardandoCanal) display.print("AGUARDANDO CANAL");
  else if (escutando) display.print("SINAL RECEBIDO");
  else display.print(conectado ? "CONECTADO" : "CONECTANDO");

  display.drawLine(0, 48, 127, 48, SSD1306_WHITE);
  desenharIconeSinal();
  display.setCursor(16, 52);
  if (conectado) {
    display.print("S:");
    display.print(rssiRecebido);
  } else {
    display.print("S:--");
  }

  desenharIconeMicrofone();
  desenharVUMeter();
  display.display();
}

// ============================================================
// INICIALIZACAO ESP-NOW
// ============================================================

bool configurarESPNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao iniciar ESP-NOW");
    return false;
  }

  if (esp_now_register_recv_cb(OnDataRecv) != ESP_OK) {
    Serial.println("Erro ao registrar callback de recebimento");
    return false;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, macDoOutroESP, 6);
  peerInfo.channel = 0; // utiliza o canal Wi-Fi atual
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  if (!esp_now_is_peer_exist(macDoOutroESP)) {
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
      Serial.println("Erro ao adicionar o outro ESP32 como peer");
      return false;
    }
  }

  Serial.println("ESP-NOW pronto: STATUS/ACK + PING/PONG + RTT + RSSI");
  Serial.printf("MAC de destino: %02X:%02X:%02X:%02X:%02X:%02X\n",
                macDoOutroESP[0], macDoOutroESP[1], macDoOutroESP[2],
                macDoOutroESP[3], macDoOutroESP[4], macDoOutroESP[5]);
  Serial.printf("MAC local: %02X:%02X:%02X:%02X:%02X:%02X\n",
                macLocal[0], macLocal[1], macLocal[2],
                macLocal[3], macLocal[4], macLocal[5]);
  Serial.println(localTemPrioridade()
    ? "Arbitragem PTT: este ESP32 tem prioridade (MAC menor)."
    : "Arbitragem PTT: o outro ESP32 tem prioridade (MAC menor).");

  return true;
}

// ============================================================
// SETUP E LOOP
// ============================================================

unsigned long ultimoDiagnostico = 0;
const unsigned long INTERVALO_DIAGNOSTICO_MS = 1000;

void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(POT_PIN, INPUT);
  pinMode(PINO_PTT, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(POT_PIN, ADC_11db);

  Wire.begin(5, 4);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("Falha ao inicializar OLED no endereco 0x3C");
  } else {
    oledPronta = true;
    display.setRotation(2);
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  WiFi.macAddress(macLocal);

  Serial.println("\nESP32 + OLED + BATERIA + ESP-NOW + PTT");
  Serial.println("Protocolo: STATUS/ACK, PING/PONG, RTT, RSSI, arbitragem e bloqueio TX/RX");
  Serial.println("PTT: interrupcao CHANGE com debounce de 35 ms.");
  Serial.println("Tela: FALANDO / AGUARDE / ESCUTANDO / OFF.");
  Serial.print("MAC local: ");
  Serial.println(WiFi.macAddress());

  if (oledPronta) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(22, 9);
    display.println("INICIALIZANDO");
    display.drawLine(8, 25, 119, 25, SSD1306_WHITE);
    display.setCursor(54, 32);
    display.println("MAC");
    display.setCursor(12, 46);
    display.println(WiFi.macAddress());
    display.display();
  }
  delay(2000);

  // Cria a fila antes de ativar o callback de recebimento ESP-NOW.
  filaRecepcao = xQueueCreate(12, sizeof(MensagemRecebida));
  if (filaRecepcao == nullptr) {
    Serial.println("ERRO: nao foi possivel criar a fila de recepcao ESP-NOW.");
  }

  // Estabelece o estado inicial do botao antes de habilitar a interrupcao.
  leituraEstavelPTT = digitalRead(PINO_PTT);
  estadoPTT = (leituraEstavelPTT == LOW);
  inicioSolicitacaoPTT = millis();
  ultimaInterrupcaoPTTUs = micros();
  ultimaInterrupcaoProcessadaUs = ultimaInterrupcaoPTTUs;
  attachInterrupt(digitalPinToInterrupt(PINO_PTT), isrBotaoPTT, CHANGE);

  if (filaRecepcao != nullptr) {
    espNowPronto = configurarESPNow();
  }

  if (!espNowPronto) {
    Serial.println("ESP-NOW nao configurado. Confira fila, MACs e placa selecionada.");
  }
}

void loop() {
  float tensaoBateria = lerTensaoBateria();
  int valorADC = analogRead(POT_PIN);

  verificarBotaoPTT();

  if (espNowPronto) {
    processarFilaRecepcao();
    atualizarPing();

    atualizarStatus(tensaoBateria, valorADC);
  }

  atualizarVUMeter();

  if (millis() - ultimoDiagnostico >= INTERVALO_DIAGNOSTICO_MS) {
    ultimoDiagnostico = millis();

    bool conectado = estaConectado();
    bool remotoSolicitou = conectado && obterPTTRemoto();
    bool falando = estaFalandoLocal();
    bool escutando = estaEscutandoRemoto();
    bool aguardando = aguardandoArbitragemPTT();

    Serial.printf("Tela: %s | PTT local: %s | PTT remoto: %s\n",
                  falando ? "FALANDO" : (aguardando ? "AGUARDE" : (escutando ? "ESCUTANDO" : "OFF")),
                  estadoPTT ? "PRESSIONADO" : "SOLTO",
                  obterPTTRemoto() ? "PRESSIONADO" : "SOLTO");

    Serial.printf(
      "PTT local: %s | bloqueado: %s | remoto solicitou: %s | TX local: %s | TX remoto: %s | RX local: %s | Conexao: %s | RSSI: %d dBm\n",
      estadoPTT ? "PRESSIONADO" : "SOLTO",
      pttBloqueadoAteSoltar ? "SIM" : "NAO",
      remotoSolicitou ? "SIM" : "NAO",
      falando ? "SIM" : "NAO",
      obterTXRemoto() ? "SIM" : "NAO",
      escutando ? "SIM" : "NAO",
      conectado ? "CONECTADO" : "CONECTANDO",
      rssiRecebido
    );

    Serial.printf("ACK STATUS: confirmados=%lu | sem ACK=%lu | tentativas atuais=%u\n",
                  (unsigned long)statusConfirmados,
                  (unsigned long)statusSemACK,
                  tentativasStatus);

    if (quantidadeRTT > 0) {
      float media = (float)somaRTT / (float)quantidadeRTT;
      Serial.printf(
        "PING/PONG RTT: ultimo=%lu ms | minimo=%lu ms | medio=%.2f ms | maximo=%lu ms | amostras=%lu | sem resposta=%lu\n",
        (unsigned long)ultimoRTT,
        (unsigned long)menorRTT,
        media,
        (unsigned long)maiorRTT,
        (unsigned long)quantidadeRTT,
        (unsigned long)pingsSemResposta
      );
    } else {
      Serial.printf(
        "PING/PONG RTT: aguardando resposta | tentativas=%u | sem resposta=%lu\n",
        tentativasPing,
        (unsigned long)pingsSemResposta
      );
    }
  }

  desenharTela(tensaoBateria);
  delay(20);
}
