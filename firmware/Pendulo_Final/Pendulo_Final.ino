/*
 * Pendulo - ESP32 | Controle II
 * Encoder: 0 graus para baixo; 180 graus no equilibrio superior.
 * Fluxo: encoder -> erro -> PID -> aceleracao -> velocidade -> pulsos STEP.
 * Comandos principais (Serial 115200): Z, BASEZERO, SIGN+/-, ARMAR, I,
 * AUTO, LIVRE, TRAVAR, P/STOP, STATUS e DADOS.
 */

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <soc/gpio_struct.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>
#include <esp_arduino_version.h>

// Pinagem do encoder e do driver A4988
constexpr uint8_t PIN_ENC_A = 32;
constexpr uint8_t PIN_ENC_B = 33;
constexpr uint8_t PIN_STEP = 25;
constexpr uint8_t PIN_DIR = 26;
constexpr uint8_t PIN_EN = 27;
// Encoder de 600 PPR: leitura em quadratura x4 = 2400 contagens por volta.
constexpr int32_t ENC_CPR = 2400;

// Modelo de referencia: G(s) = 1/(J*s^2 - q), com J = m*l^2 e q = m*g*l.
constexpr float MASSA_HASTE_KG      = 0.0085f;
constexpr float COMPRIMENTO_HASTE_M = 0.29f;
constexpr float GRAVIDADE           = 9.81f;

// Inercia do modelo, em kg*m^2.
constexpr float J_HASTE = MASSA_HASTE_KG * COMPRIMENTO_HASTE_M * COMPRIMENTO_HASTE_M;
// Coeficiente gravitacional m*g*l, em N*m.
constexpr float Q_HASTE = MASSA_HASTE_KG * GRAVIDADE * COMPRIMENTO_HASTE_M;

// PID ideal: K*(s^2 + Z*s + 1.5*Z^2)/s; Z parametriza dois zeros complexos.
constexpr float K_LGR = 0.015601f;
constexpr float Z_LGR = 5.9888f;

constexpr float KP = K_LGR * Z_LGR;
constexpr float KI = K_LGR * Z_LGR * Z_LGR * 1.5f;
constexpr float KD = K_LGR;

// Velocidade angular atualizada nominalmente a cada 20 ms.
constexpr uint32_t TICKS_ENTRE_DERIVADAS = 20;
// Escala empirica do esforco PID para aceleracao em passos/s^2.
constexpr float K_ACIONAMENTO = 600000.0f;
constexpr float K_POS_BASE    = 0.0000005f;
constexpr float K_VEL_BASE    = 0.0000025f;

// Limites de movimento e condicoes de inicio/corte do controle.
constexpr int32_t LIM_BASE_STEP = 1500;

constexpr float VEL_MAX_STEP_S = 1000.0f;
constexpr float AC_MAX_STEP_S2 = 6000.0f;

constexpr float ERRO_INICIO_DEG = 10.0f;
constexpr float VEL_INICIO_DEG_S = 20.0f;

constexpr uint32_t ESTABILIDADE_MIN_MS = 100;
constexpr float ERRO_CORTE_DEG = 35.0f;
constexpr float VEL_CORTE_DEG_S = 400.0f;

constexpr uint32_t DURACAO_REAL_MS = 5000;
constexpr uint32_t DURACAO_SIM_MS = 2200;
constexpr uint32_t ARMAR_VALIDADE_MS = 15000;
constexpr float AUTO_DESVIO_DISPARO_DEG = 0.45f;
constexpr float AUTO_OMEGA_MIN_DEG_S = 7.0f;
constexpr float AUTO_OMEGA_MAX_DEG_S = 60.0f;
constexpr uint32_t AUTO_PRONTO_TIMEOUT_MS = 3000;

// Timer de 20 kHz: encoder e STEP. A cada 20 ticks, sinaliza o PID de 1 kHz.
constexpr uint32_t TIMER_HZ = 20000;
constexpr uint32_t AMOSTRAS_POR_PID = 20;
constexpr float DT = 0.001f;
constexpr uint32_t MAX_ATRASO_PID_TICKS = 8;
constexpr uint32_t WATCHDOG_ISR_TICKS = 1000;

constexpr uint32_t STEP_MASK = (1UL << PIN_STEP);
constexpr uint32_t DIR_MASK = (1UL << PIN_DIR);

hw_timer_t *timer20k = nullptr;

// Variaveis compartilhadas entre a interrupcao e o laco principal.
volatile int32_t g_enc = 0;
volatile uint8_t g_ab_prev = 0;
volatile uint32_t g_ticks_pid = 0;
volatile uint32_t g_ticks_isr = 0;
volatile uint32_t g_ultimo_kick = 0;
volatile uint8_t g_divisor = 0;
volatile bool g_habilitar_pulsos = false;
volatile bool g_falha_timer = false;
volatile int8_t g_dir_solicitada = +1;
volatile int8_t g_dir_aplicada = +1;
volatile uint32_t g_incremento_fase = 0;
volatile uint32_t g_fase = 0;
volatile bool g_step_alto = false;
volatile int32_t g_base_step = 0;
volatile uint32_t g_total_pulsos = 0;

// Tabela de transicoes das fases A/B para contar sentido e deslocamento.
static const int8_t DRAM_ATTR QUAD[16] = {
   0,-1, 1, 0,
   1, 0, 0,-1,
  -1, 0, 0, 1,
   0, 1,-1, 0
};

static inline uint8_t IRAM_ATTR lerABrapido() {
  uint32_t in = GPIO.in1.val;
  return (uint8_t)((((in >> (PIN_ENC_A - 32)) & 1U) << 1) |
                    ((in >> (PIN_ENC_B - 32)) & 1U));
}

// Interrupcao: le o encoder, marca o periodo PID e gera pulsos por acumulador de fase.
// Interrompe os pulsos se houver atraso do laco ou limite estimado da base.
void IRAM_ATTR rotina20k() {
  uint8_t ab = lerABrapido();
  g_enc += QUAD[(g_ab_prev << 2) | ab];
  g_ab_prev = ab;

  ++g_ticks_isr;
  if (++g_divisor >= AMOSTRAS_POR_PID) {
    g_divisor = 0;
    ++g_ticks_pid;
  }

  if (g_step_alto) {
    REG_WRITE(GPIO_OUT_W1TC_REG, STEP_MASK);
    g_step_alto = false;
    return;
  }

  if (!g_habilitar_pulsos || g_incremento_fase == 0) {
    g_fase = 0;
    return;
  }

  if ((uint32_t)(g_ticks_isr - g_ultimo_kick) > WATCHDOG_ISR_TICKS) {
    g_habilitar_pulsos = false;
    g_falha_timer = true;
    return;
  }

  int8_t dir = g_dir_solicitada;
  if (dir != g_dir_aplicada) {
    REG_WRITE(dir > 0 ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, DIR_MASK);
    g_dir_aplicada = dir;
    g_fase = 0;
    return;
  }

  uint32_t anterior = g_fase;
  g_fase += g_incremento_fase;
  if (g_fase < anterior) {
    if ((dir > 0 && g_base_step >= LIM_BASE_STEP) ||
        (dir < 0 && g_base_step <= -LIM_BASE_STEP)) {
      g_habilitar_pulsos = false;
      g_falha_timer = true;
      return;
    }
    REG_WRITE(GPIO_OUT_W1TS_REG, STEP_MASK);
    g_step_alto = true;
    g_base_step += dir;
    ++g_total_pulsos;
  }
}

// PARADO: motor parado; SIM: calcula sem acionar; REAL: controla o motor.
enum Modo : uint8_t { PARADO, SIM, REAL };
Modo modo = PARADO;
bool modoSempreLivre = false;
bool zeroOK = false;
bool baseOK = false;
bool armado = false;
bool prontoAnunciado = false;
uint32_t ultimoAvisoEsperaMs = 0;
bool autoSolicitado = false;
bool autoPronto = false;
uint32_t momentoAutoPronto = 0;
float anguloAutoPronto = 180.0f;
bool topoVisitado = false;
int polaridade = 0;
int32_t zeroContador = 0;
int32_t contadorAnterior = 0;
uint32_t tickAnterior = 0;
uint32_t instanteArmado = 0;
uint32_t pulsosNoInicio = 0;
uint32_t inicioTopoEstavelMs = 0;
uint32_t topoEstavelAtualMs = 0;
uint32_t inicioModo = 0;
float angulo = 0, erro = -180, omegaRadS = 0;
float integral = 0;
int32_t contadorDerivAnterior = 0;
uint32_t tickDerivAnterior = 0;
float velocidadePassos = 0, aceleracaoPassos = 0;
float pseudoEsforco = 0;
bool saidaSaturada = false;
char ultimoMotivo[70] = "nao executado";

struct Registro {
  uint16_t tempo_ms;
  float theta_deg;
  float erro_deg;
  float omega_deg_s;
  float aceleracao_step_s2;
  float velocidade_step_s;
  int32_t base_step;
  uint8_t saturada;
};
constexpr uint16_t TAM_REGISTRO = 1024;
Registro registros[TAM_REGISTRO];
uint16_t quantReg = 0;
uint8_t divisorLog = 0;
char linha[50];
uint8_t indice = 0;

static void motorPararImediato() {
  g_habilitar_pulsos = false;
  g_incremento_fase = 0;
  digitalWrite(PIN_EN, HIGH);
  velocidadePassos = 0;
}

// Converte velocidade em passos/s para direcao e frequencia de pulsos do timer.
static void comandarPassos(float freq) {
  if (modo != REAL) return;
  freq = constrain(freq, -VEL_MAX_STEP_S, VEL_MAX_STEP_S);
  g_dir_solicitada = (freq >= 0.0f) ? +1 : -1;
  float modulo = fabsf(freq);
  if (modulo < 0.5f) {
    g_incremento_fase = 0;
    return;
  }
  const double escala = 4294967296.0 / (double)TIMER_HZ;
  g_incremento_fase = (uint32_t)((double)modulo * escala);
}

static void parar(const char* motivo) {
  bool eraReal = (modo == REAL);
  motorPararImediato();
  modo = PARADO;
  armado = false;
  prontoAnunciado = false;
  autoSolicitado = false;
  autoPronto = false;
  integral = 0;
  aceleracaoPassos = 0;
  saidaSaturada = false;
  if (eraReal) baseOK = false;
  strncpy(ultimoMotivo, motivo, sizeof(ultimoMotivo) - 1);
  ultimoMotivo[sizeof(ultimoMotivo) - 1] = '\0';
  Serial.printf("PARADA: %s | base_est=%ld STEP | pulsos_emitidos=%lu | amostras=%u\n",
                ultimoMotivo, (long)g_base_step,
                (unsigned long)(g_total_pulsos - pulsosNoInicio), (unsigned)quantReg);
}

// Converte contagens em angulo e estima a velocidade por diferenca de contagens.
static void atualizarMedicao() {
  int32_t atual = g_enc;
  int32_t delta = atual - contadorAnterior;
  contadorAnterior = atual;
  if (abs(delta) > 100) {
    if (modo != PARADO) parar("salto de encoder");
    return;
  }
  uint32_t tickAtual = g_ticks_pid;
  uint32_t nTicks = tickAtual - tickDerivAnterior;
  if (nTicks >= TICKS_ENTRE_DERIVADAS) {
    int32_t deltaDeriv = atual - contadorDerivAnterior;
    float dtDeriv = nTicks * DT;

    omegaRadS = deltaDeriv * (2.0f * PI / ENC_CPR) / dtDeriv;

    contadorDerivAnterior = atual;
    tickDerivAnterior = tickAtual;
  }

  int32_t relativo = atual - zeroContador;
  if (abs(relativo) >= ENC_CPR * 4 / 9) topoVisitado = true;
  float thetaBruta = relativo * (360.0f / ENC_CPR);
  angulo = fmodf(thetaBruta, 360.0f);
  if (angulo < 0) angulo += 360.0f;
  erro = remainderf(180.0f - angulo, 360.0f);

  if (modo == PARADO && baseOK && topoVisitado &&
      fabsf(erro) <= ERRO_INICIO_DEG &&
      fabsf(omegaRadS * 180.0f / PI) <= VEL_INICIO_DEG_S) {
    uint32_t ms = millis();
    if (inicioTopoEstavelMs == 0) inicioTopoEstavelMs = ms;
    topoEstavelAtualMs = ms - inicioTopoEstavelMs;
  } else {
    inicioTopoEstavelMs = 0;
    topoEstavelAtualMs = 0;
  }
}

// PID discreto em radianos: proporcional, integral com decaimento e derivada na medicao.
static void atualizarPID(float dt) {
  const float DEG_RAD = PI / 180.0f;
  const float eRad = erro * DEG_RAD;
  const float dDireto = -omegaRadS;
  const float novoI = integral * 0.995f + eRad * dt;
  const int sinalCalculo = (modo == SIM && polaridade == 0) ? -1 : polaridade;
  const float compensacaoBase =
      K_POS_BASE * (float)g_base_step * K_ACIONAMENTO +
      K_VEL_BASE * velocidadePassos * K_ACIONAMENTO;

  const float esforcoTeste = KP * eRad + KI * novoI + KD * dDireto;
  const float accelTeste =
      sinalCalculo * esforcoTeste * K_ACIONAMENTO - compensacaoBase;

  // Aceita a nova integral somente sem atingir os limites de aceleracao e velocidade.
  if (fabsf(accelTeste) < AC_MAX_STEP_S2 &&
      fabsf(velocidadePassos) < VEL_MAX_STEP_S) {
    integral = novoI;
  }

  // Soma P + I + D, aplica a escala do acionamento e limita a aceleracao.
  pseudoEsforco = KP * eRad + KI * integral + KD * dDireto;
  const float acelBruta =
      sinalCalculo * pseudoEsforco * K_ACIONAMENTO - compensacaoBase;
  aceleracaoPassos = constrain(acelBruta, -AC_MAX_STEP_S2, AC_MAX_STEP_S2);
  saidaSaturada = fabsf(acelBruta) >= AC_MAX_STEP_S2;

  if (modo != REAL) {
    velocidadePassos = 0;
    return;
  }

  // Integra aceleracao em velocidade, limita e envia ao gerador STEP.
  velocidadePassos += aceleracaoPassos * dt;
  velocidadePassos = constrain(velocidadePassos, -VEL_MAX_STEP_S, VEL_MAX_STEP_S);
  comandarPassos(velocidadePassos);
}

// Guarda amostras para posterior exportacao CSV pelo comando DADOS.
static void registrar() {
  if (++divisorLog < 5) return;
  divisorLog = 0;
  if (quantReg >= TAM_REGISTRO) return;
  Registro &r = registros[quantReg++];
  r.tempo_ms = (uint16_t)(millis() - inicioModo);
  r.theta_deg = angulo;
  r.erro_deg = erro;
  r.omega_deg_s = omegaRadS * 180.0f / PI;
  r.aceleracao_step_s2 = aceleracaoPassos;
  r.velocidade_step_s = velocidadePassos;
  r.base_step = g_base_step;
  r.saturada = saidaSaturada ? 1 : 0;
}

// Executa o controle no periodo sinalizado pelo timer, usando o dt decorrido.
static void atualizarControle() {
  uint32_t ticks = g_ticks_pid;
  uint32_t atraso = ticks - tickAnterior;
  if (atraso == 0) return;
  tickAnterior = ticks;
  g_ultimo_kick = g_ticks_isr;

  if (modo == REAL && atraso > MAX_ATRASO_PID_TICKS) {
    parar("ciclo PID atrasado");
    return;
  }

  float dt = (float)atraso * DT;
  atualizarMedicao();

  if (modo == PARADO) return;

  if (modo == REAL && g_falha_timer) {
    parar("limitador ou watchdog do timer");
    return;
  }

  if (fabsf(erro) > (modo == REAL ? ERRO_CORTE_DEG : 10.0f) ||
      fabsf(omegaRadS * 180.0f / PI) > VEL_CORTE_DEG_S) {
    parar("haste saiu da zona do topo");
    return;
  }

  atualizarPID(dt);
  registrar();
}

// Confere calibracao, posicao da base e estabilidade da haste antes da partida armada.
static bool prontoNoTopo() {
  return zeroOK && baseOK && topoVisitado &&
         fabsf(erro) <= ERRO_INICIO_DEG &&
         fabsf(omegaRadS * 180.0f / PI) <= VEL_INICIO_DEG_S &&
         topoEstavelAtualMs >= ESTABILIDADE_MIN_MS &&
         g_base_step == 0;
}

static void iniciar(bool real, bool porAuto = false);

// Gerencia o estado PRONTO e, em AUTO, detecta o movimento apos a soltura.
static void atualizarAvisoPronto() {
  if (modo != PARADO || !armado) return;

  uint32_t agora = millis();
  if (autoSolicitado && !autoPronto &&
      (uint32_t)(agora - ultimoAvisoEsperaMs) >= 1200) {
    ultimoAvisoEsperaMs = agora;
    Serial.printf("AUTO AGUARDANDO: theta=%.2f erro=%+.2f omega=%+.2f estavel=%lu/%lu ms sinal=%d; MOTOR OFF\n",
      angulo, erro, omegaRadS * 180.0f / PI,
      (unsigned long)topoEstavelAtualMs, (unsigned long)ESTABILIDADE_MIN_MS,
      polaridade);
  }
  if ((uint32_t)(agora - instanteArmado) > ARMAR_VALIDADE_MS) {
    armado = false; prontoAnunciado = false;
    autoSolicitado = false; autoPronto = false;
    Serial.println("ARMAMENTO EXPIRADO; motor desligado.");
    return;
  }

  if (autoSolicitado && autoPronto) {
    if ((uint32_t)(agora - momentoAutoPronto) > AUTO_PRONTO_TIMEOUT_MS ||
        fabsf(erro) > ERRO_INICIO_DEG) {
      armado = false; autoSolicitado = false; autoPronto = false;
      prontoAnunciado = false;
      Serial.println("AUTO CANCELADO: fora da faixa ou tempo de soltura excedido.");
      return;
    }
    float deslocamento = fabsf(remainderf(angulo - anguloAutoPronto, 360.0f));
    float velocidade = fabsf(omegaRadS * 180.0f / PI);
    if ((uint32_t)(agora - momentoAutoPronto) >= 20 &&
        deslocamento >= AUTO_DESVIO_DISPARO_DEG &&
        velocidade >= AUTO_OMEGA_MIN_DEG_S &&
        velocidade <= AUTO_OMEGA_MAX_DEG_S) {
      iniciar(true, true);
      return;
    }
  }

  if (prontoNoTopo()) {
    if (!prontoAnunciado) {
      prontoAnunciado = true;
      Serial.printf("PRONTO: theta=%.2f erro=%+.2f omega=%+.2f\n",
          angulo, erro, omegaRadS * 180.0f / PI);
    }
    if (autoSolicitado && !autoPronto) {
      autoPronto = true;
      momentoAutoPronto = agora;
      anguloAutoPronto = angulo;
      Serial.println("AUTO: monitorando movimento apos soltura REMOTA; motor ainda OFF.");
    }
  } else if (!autoPronto) {
    prontoAnunciado = false;
  }
}

// Valida as condicoes de partida e reinicia os estados do controlador.
static void iniciar(bool real, bool porAuto) {
  if (modo != PARADO) {
    Serial.println("BLOQUEADO: ensaio em andamento"); return;
  }
  bool condicaoAuto = porAuto && autoSolicitado && autoPronto &&
      fabsf(erro) <= ERRO_INICIO_DEG &&
      fabsf(omegaRadS * 180.0f / PI) <= AUTO_OMEGA_MAX_DEG_S &&
      g_base_step == 0;
  if (!prontoNoTopo() && !condicaoAuto) {
    Serial.printf("AGUARDE PRONTO: erro=%+.2f omega=%+.2f estavel=%lu/%lu ms topo=%d baseOK=%d base=%ld\n",
       erro, omegaRadS * 180.0f / PI,
       (unsigned long)topoEstavelAtualMs, (unsigned long)ESTABILIDADE_MIN_MS,
       (int)topoVisitado, (int)baseOK, (long)g_base_step); return;
  }
  if (real && (polaridade == 0 || !armado ||
      millis() - instanteArmado > ARMAR_VALIDADE_MS)) {
    armado = false;
    prontoAnunciado = false;
    Serial.println("BLOQUEADO: selecione SIGN+/- e execute ARMAR");
    return;
  }
  armado = false;
  prontoAnunciado = false;
  autoSolicitado = false;
  autoPronto = false;
  modo = real ? REAL : SIM;
  integral = 0;
  pseudoEsforco = 0;
  velocidadePassos = 0;
  aceleracaoPassos = 0;
  saidaSaturada = false;
  quantReg = 0;
  divisorLog = 0;
  inicioModo = millis();
  pulsosNoInicio = g_total_pulsos;
  g_falha_timer = false;
  g_ultimo_kick = g_ticks_isr;
  if (real) {
    g_dir_solicitada = +1;
    g_incremento_fase = 0;
    digitalWrite(PIN_EN, LOW);
    g_habilitar_pulsos = true;
    Serial.printf("PID REAL: MOTOR HABILITADO; theta=%.2f erro=%+.2f omega=%+.2f polaridade=%d\n",
        angulo, erro, omegaRadS * 180.0f / PI, polaridade);
  } else {
    motorPararImediato();
    Serial.println("SIM: PID calculado; motor desabilitado.");
  }
}

static void mostrarLog() {
  if (modo != PARADO) { Serial.println("LOG indisponivel enquanto controla"); return; }
  Serial.println("t_ms,theta_deg,erro_deg,omega_deg_s,ac_step_s2,v_step_s,base_cmd_step,saturado");
  for (uint16_t i=0; i<quantReg; ++i) {
    const Registro &r = registros[i];
    Serial.printf("%u,%.3f,%+.3f,%+.3f,%+.1f,%+.1f,%ld,%u\n",
      (unsigned)r.tempo_ms, r.theta_deg, r.erro_deg, r.omega_deg_s,
      r.aceleracao_step_s2, r.velocidade_step_s, (long)r.base_step,
      (unsigned)r.saturada);
  }
  Serial.println("FIM_DADOS");
}

// Interpreta os comandos recebidos pela Serial.
static void comando(const char* texto) {
  if (!strcmp(texto, "P") || !strcmp(texto, "STOP")) {
    parar("parada remota"); return;
  }
  if (!strcmp(texto, "STATUS")) {
    Serial.printf("V21.1 modo=%u theta=%.2f erro=%+.2f omega=%+.2f base=%ld armado=%d sign=%d estavel_ms=%lu sat=%d\n",
      (unsigned)modo, angulo, erro, omegaRadS * 180.0f / PI,
      (long)g_base_step, armado, polaridade,
      (unsigned long)topoEstavelAtualMs, saidaSaturada);
    return;
  }
  if (modo != PARADO) {
    Serial.println("BLOQUEADO: controle em andamento; P para interromper");
    return;
  }
  if (!strcmp(texto, "Z")) {
    zeroContador = g_enc;
    contadorAnterior = g_enc;
    zeroOK = true; topoVisitado = false; armado = false; prontoAnunciado = false; autoSolicitado = false; autoPronto = false;
    inicioTopoEstavelMs = 0; topoEstavelAtualMs = 0;
    angulo = 0; erro = -180; omegaRadS = 0;
    contadorDerivAnterior = g_enc;
    tickDerivAnterior = g_ticks_pid;
    Serial.println("ZERO definido: haste para baixo"); return;
  }

  if (!strcmp(texto, "Z+")) {
    zeroContador += 1;
    Serial.printf("Zero micro-ajustado: %ld (Compensando deriva)\n", (long)zeroContador);
    return;
  }
  if (!strcmp(texto, "Z-")) {
    zeroContador -= 1;
    Serial.printf("Zero micro-ajustado: %ld (Compensando deriva)\n", (long)zeroContador);
    return;
  }
  if (!strcmp(texto, "RAW")) {
    Serial.printf("Encoder Bruto (Raw): %ld\n", (long)g_enc);
    return;
  }
  if (!strcmp(texto, "BASEZERO")) {
    g_base_step = 0;
    baseOK = true; armado = false; prontoAnunciado = false; autoSolicitado = false; autoPronto = false;
    inicioTopoEstavelMs = 0; topoEstavelAtualMs = 0;
    Serial.println("BASEZERO definido"); return;
  }
  if (!strcmp(texto, "SIGN+")) {
    polaridade = +1; armado = false; prontoAnunciado = false; autoSolicitado = false; autoPronto = false;
    Serial.println("SIGN+ selecionado"); return;
  }
  if (!strcmp(texto, "SIGN-")) {
    polaridade = -1; armado = false; prontoAnunciado = false; autoSolicitado = false; autoPronto = false;
    Serial.println("SIGN- selecionado"); return;
  }
  if (!strcmp(texto, "SIM")) {
    iniciar(false); return;
  }
  if (!strcmp(texto, "AUTO_TESTE") || !strcmp(texto, "AUTO")) {
    if (!zeroOK || !baseOK || polaridade == 0 || g_base_step != 0) {
      Serial.println("BLOQUEADO AUTO: defina Z, BASEZERO e SIGN+ ou SIGN-.");
      return;
    }
    armado = true; autoSolicitado = true; autoPronto = false;
    ultimoAvisoEsperaMs = millis();
    prontoAnunciado = false; instanteArmado = millis();
    Serial.println("AUTO ARMADO: Levante a haste e aguarde PRONTO no serial.");
    return;
  }
  if (!strcmp(texto, "ARMAR")) {
    if (!zeroOK || !baseOK || polaridade == 0 || g_base_step != 0) {
      armado = false; prontoAnunciado = false;
      Serial.println("BLOQUEADO ARMAR"); return;
    }
    armado = true; autoSolicitado = false; autoPronto = false; prontoAnunciado = false; instanteArmado = millis();
    Serial.println("ARMADO. Aguarde PRONTO e envie I.");
    return;
  }
  if (!strcmp(texto, "I")) {
    iniciar(true); return;
  }
  if (!strcmp(texto, "DADOS")) {
    mostrarLog(); return;
  }
  // LIVRE permite partida direta e reinicio automatico ao retornar perto do topo.
  if (!strcmp(texto, "LIVRE")) {
    polaridade = -1;
    baseOK = true;
    g_base_step = 0;
    topoVisitado = true;
    armado = true;
    autoSolicitado = false;
    autoPronto = false;
    modoSempreLivre = true;
    instanteArmado = millis();

    if (fabsf(erro) <= 35.0f) {
      modo = REAL;
      integral = 0;
      pseudoEsforco = 0;
      velocidadePassos = 0;
      aceleracaoPassos = 0;
      saidaSaturada = false;
      quantReg = 0;
      divisorLog = 0;
      inicioModo = millis();
      pulsosNoInicio = g_total_pulsos;
      g_falha_timer = false;
      g_ultimo_kick = g_ticks_isr;
      g_dir_solicitada = +1;
      g_incremento_fase = 0;
      digitalWrite(PIN_EN, LOW);
      g_habilitar_pulsos = true;
      Serial.printf("LIVRE: PID DISPARADO AGORA; theta=%.2f erro=%+.2f omega=%+.2f\n",
          angulo, erro, omegaRadS * 180.0f / PI);
    } else {
      Serial.printf("LIVRE ARMADO: leve a haste ao topo (erro atual=%+.2f graus).\n", erro);
    }
    return;
  }
  if (!strcmp(texto, "TRAVAR")) {
    modoSempreLivre = false;
    Serial.println("Modo livre desativado.");
    return;
  }
  Serial.println("Comando desconhecido. Use Z, BASEZERO, SIGN+, AUTO, ARMAR, I");
}

static void lerSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (indice) {
        linha[indice] = '\0';
        comando(linha);
        indice = 0;
      }
    } else if (indice < sizeof(linha)-1) {
      linha[indice++] = c;
    }
  }
}

// Inicializa pinos, Serial e timer, mantendo o motor inicialmente desabilitado.
void setup() {
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, HIGH);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
  digitalWrite(PIN_DIR, HIGH);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  Serial.begin(115200);
  g_ab_prev = lerABrapido();

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  timer20k = timerBegin(1000000);
  if (timer20k) {
    timerAttachInterrupt(timer20k, &rotina20k);
    timerAlarm(timer20k, 1000000UL / TIMER_HZ, true, 0);
  }
#else
  timer20k = timerBegin(0, 80, true);
  if (timer20k) {
    timerAttachInterrupt(timer20k, &rotina20k, true);
    timerAlarmWrite(timer20k, 1000000UL / TIMER_HZ, true);
    timerAlarmEnable(timer20k);
  }
#endif
  if (!timer20k) {
    Serial.println("ERRO TIMER");
    while (true) delay(1000);
  }
  tickAnterior = g_ticks_pid;
  tickDerivAnterior = g_ticks_pid;
  contadorDerivAnterior = g_enc;
  Serial.println("SISTEMA PRONTO - LIMITES RELAXADOS");
}

void loop() {
  atualizarControle();
  lerSerial();

  // No modo LIVRE, uma parada pode ser seguida de reinicio nesta janela angular.
  if (modoSempreLivre && modo == PARADO && fabsf(erro) <= 25.0f) {
    polaridade = -1;
    baseOK = true;
    g_base_step = 0;
    topoVisitado = true;
    armado = true;
    instanteArmado = millis();
    modo = REAL;
    integral = 0;
    pseudoEsforco = 0;
    velocidadePassos = 0;
    aceleracaoPassos = 0;
    saidaSaturada = false;
    quantReg = 0;
    divisorLog = 0;
    inicioModo = millis();
    pulsosNoInicio = g_total_pulsos;
    g_falha_timer = false;
    g_ultimo_kick = g_ticks_isr;
    g_dir_solicitada = +1;
    g_incremento_fase = 0;
    digitalWrite(PIN_EN, LOW);
    g_habilitar_pulsos = true;
    Serial.printf("LIVRE AUTO: PID DISPARADO; theta=%.2f erro=%+.2f\n", angulo, erro);
  }

  atualizarAvisoPronto();
}
