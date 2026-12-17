// WhiteBoat - controle da plataforma de troca de bateria - V6
// Placa:   BIGTREETECH Octopus MAX EZ V1.0 (STM32H723ZET6)
// Drivers: 10x EZ2209 (um por motor)
// IDE:     Arduino IDE + pacote "STM32 MCU based boards" (STM32duino)
// Bibliotecas: AccelStepper e TMCStepper
//
// Menu Ferramentas: Placa "Generic STM32H7 series" > "Generic H723ZETx"
//   USB support: CDC (generic 'Serial') | USB speed: High Speed in Full Speed mode
//   Upload method: STM32CubeProgrammer (DFU), com BOOT pressionado ao dar RESET
//   Atencao: gravar assim apaga o bootloader de cartao SD que vem na placa.
// Monitor serial: 115200, com fim de linha (Nova linha). Digite 'ajuda'.
//
// STAND_BY > ATERRISSAGEM > HUNT (Y puxa + X fecha) > MOVENDO_Z > TROCA_BATERIA
// > RETORNO_Z > RETORNO_Y (Y volta + empurrador avanca) > EXPANSAO_X > STAND_BY

#include <Arduino.h>
#include <AccelStepper.h>
#include <TMCStepper.h>
#include <string.h>
#include <stdlib.h>

//==================== AJUSTES ===============================================
// Tudo marcado com (PROVISORIO) precisa ser medido na plataforma.

// 1 = passo completo. CONFIRMADO: os 13100 passos do elevador foram medidos no CNC
// Shield sem jumpers M0/M1/M2. Se mudar aqui, todos os cursos mudam junto.
const int MICROPASSOS = 1;

const int CORRENTE_RMS = 1000;          // mA por bobina (NEMA 17 de 1,6 A)
const float CORRENTE_PARADO = 0.4;      // fracao da corrente com o motor parado

// Cursos em passos, contados a partir do fim de curso inicial (zero)
const long CURSO_X     = 800;           // (PROVISORIO) maximo de cada lado da pinca
const long CURSO_Y     = 1600;          // (PROVISORIO) maximo do puxador
const long CURSO_YEMP  = 1600;          // (PROVISORIO) empurrador
const long Z_TOPO      = 13100;         // MEDIDO: a milimetros do limite da estrutura
const long CURSO_GARRA = 800;           // (PROVISORIO) garra fechada
const long CURSO_AVANCO = 800;          // (PROVISORIO) garra estendida

// Duas baias, uma em cima da outra: baia 1 = embaixo, baia 2 = em cima.
// Uma guarda a bateria carregada e a outra fica vazia; a cada troca isso se inverte.
const int NUM_BAIAS = 2;
const long Z_BAIA[NUM_BAIAS] = {0, 3000};                   // (PROVISORIO)

const float VEL = 800.0;                // passos/s
const float ACEL = 200.0;               // passos/s2
const float VEL_ZERAR = 300.0;          // velocidade ao procurar o zero
const long RECUO = 200;                 // solta o fim de curso antes de zerar
const long TOLERANCIA = 200;            // erro de posicao aceito antes de dar falha

const unsigned long TEMPO_POUSO = 2000; // sensor acionado sem parar = pousou
const unsigned long PAUSA_TROCA = 500;  // acomodacao entre os passos da troca
const unsigned long TEMPO_FILTRO = 3;   // ms, ignora ruido nos fins de curso

// LOW  = chave normalmente aberta, ligada ao GND (como nas versoes anteriores)
// HIGH = chave normalmente fechada: fio rompido tambem conta como acionado
const int ACIONADO = LOW;

//==================== ENTRADAS ==============================================
enum Entrada {
    X1_INI, X2_INI, Y_INI, Z_INI, Z_FIM, Y_FIM,         // conectores STOP
    X1_TOQUE, X2_TOQUE, YEMP_INI, GARRA_INI, AVANCO_INI,// conectores de termistor
    GARRA_FIM, AVANCO_FIM, POUSO, BOTAO_EMER,           // outros conectores
    NUM_ENTRADAS, NENHUMA = -1
};

struct ConfigEntrada { uint32_t pino; const char *nome; };

const ConfigEntrada ENTRADAS[NUM_ENTRADAS] = {
    {PF0,  "X1 inicio      (M1-STOP)"},
    {PF2,  "X2 inicio      (M2-STOP)"},
    {PF4,  "Y inicio       (M3-STOP)"},
    {PF3,  "Z embaixo      (M4-STOP)"},
    {PF1,  "Z em cima      (M5-STOP)"},
    {PC15, "Y fim          (M6-STOP)"},
    {PB0,  "X1 tocou drone (TH0)"},
    {PC5,  "X2 tocou drone (TH1)"},
    {PC4,  "Empurr. inicio (TH2)"},
    {PA7,  "Garra aberta   (TH3)"},
    {PB1,  "Avanco recolh. (TB)"},
    {PC0,  "Garra fechada  (FWS adc1)"},
    {PF10, "Avanco estend. (FWS adc2)"},
    {PB15, "Pouso          (PROBE)"},
    {PB14, "Emergencia     (SERVOS)"},
};

bool entradaAtiva[NUM_ENTRADAS];
unsigned long entradaMudou[NUM_ENTRADAS];

//==================== MOTORES ===============================================
enum Motor { M_X1, M_X2, M_Y1, M_Y2, M_E1, M_E2, M_Z1, M_Z2, M_GARRA, M_AVANCO, NUM_MOTORES };

struct ConfigMotor {
    const char *nome;
    uint32_t step, dir, en, uart;
    bool inverte;                       // troque se o motor girar ao contrario
    long curso;
    int ini, fim;                       // fins de curso deste motor
};

const ConfigMotor CFG[NUM_MOTORES] = {
    // nome     STEP  DIR   EN    UART   inverte  curso         inicio      fim
    {"X1",     PC13, PC14, PE6,  PG14,  false,   CURSO_X,      X1_INI,     NENHUMA},    // Motor-1
    {"X2",     PE4,  PE5,  PE3,  PG13,  true,    CURSO_X,      X2_INI,     NENHUMA},    // Motor-2
    {"Y1",     PE1,  PE0,  PE2,  PG12,  false,   CURSO_Y,      Y_INI,      Y_FIM},      // Motor-3
    {"Y2",     PB8,  PB9,  PB7,  PG11,  true,    CURSO_Y,      Y_INI,      Y_FIM},      // Motor-4
    {"Emp1",   PB5,  PB4,  PB6,  PG10,  false,   CURSO_YEMP,   YEMP_INI,   NENHUMA},    // Motor-5
    {"Emp2",   PG15, PB3,  PD5,  PG9,   true,    CURSO_YEMP,   YEMP_INI,   NENHUMA},    // Motor-6
    {"Z1",     PD3,  PD2,  PD4,  PD7,   false,   Z_TOPO,       Z_INI,      Z_FIM},      // Motor-7
    {"Z2",     PA10, PA9,  PA15, PD6,   true,    Z_TOPO,       Z_INI,      Z_FIM},      // Motor-8
    {"Garra",  PA8,  PC7,  PC9,  PG8,   false,   CURSO_GARRA,  GARRA_INI,  GARRA_FIM},  // Motor-9
    {"Avanco", PG6,  PC6,  PC8,  PG7,   false,   CURSO_AVANCO, AVANCO_INI, AVANCO_FIM}, // Motor-10
};

const uint32_t PINOS_COOLER[] = {PA6, PA5, PA4};            // FAN0, FAN1, FAN2

AccelStepper *motor[NUM_MOTORES];
bool zerado[NUM_MOTORES];               // posicao confiavel
bool bateuIni[NUM_MOTORES];             // encostou no inicio no ultimo movimento
bool bateuFim[NUM_MOTORES];             // encostou no fim / no drone
bool driversOk = false;
bool ligados = false;

//==================== ESTADOS ===============================================
enum EstadoAtualMotores {
    STAND_BY, ZERAMENTO, ATERRISSAGEM, HUNT, MOVENDO_Z, TROCA_BATERIA,
    RETORNO_Z, RETORNO_Y, EXPANSAO_X, STOP, EMER_STT
};
const char *NOME_ESTADO[] = {
    "STAND_BY", "ZERAMENTO", "ATERRISSAGEM", "HUNT", "MOVENDO_Z", "TROCA_BATERIA",
    "RETORNO_Z", "RETORNO_Y", "EXPANSAO_X", "STOP", "EMER_STT"
};
EstadoAtualMotores estadoatual = STAND_BY;
unsigned long inicioEstado = 0;
unsigned long inicioPouso = 0;

enum EstadoBaia { VAZIA, CARREGADA, CARREGANDO };
const char *NOME_BAIA[] = {"vazia", "carregada", "carregando"};
EstadoBaia baia[NUM_BAIAS] = {VAZIA, VAZIA};
bool baiasConferidas = false;           // ao ligar, informe com 'cheia 1' ou 'cheia 2'
int baiaVelha = -1, baiaNova = -1;
bool acionarDepois = false;             // 'atv' pediu zeramento antes de comecar

// Ao ligar nao da para saber se ficou bateria na garra: exige confirmacao.
bool garraOcupada = true;

enum AcaoTroca { ABRIR, FECHAR, ESTENDER, RECOLHER, IR_VELHA, IR_NOVA, IR_TOPO };

//==================== MOVIMENTO =============================================
void ligarMotores(bool liga){
    for (int i = 0; i < NUM_MOTORES; i++){
        digitalWrite(CFG[i].en, liga ? LOW : HIGH);
        if (!liga) zerado[i] = false;   // solto pode sair do lugar
    }
    for (uint32_t p : PINOS_COOLER) digitalWrite(p, liga ? HIGH : LOW);
    ligados = liga;
}

// Para na hora, sem rampa, e mantem a contagem de passos
void pararJa(int i){ motor[i]->setCurrentPosition(motor[i]->currentPosition()); }

bool parado(){
    for (int i = 0; i < NUM_MOTORES; i++) if (motor[i]->distanceToGo() != 0) return false;
    return true;
}

void irPara(int i, long alvo){
    bateuIni[i] = bateuFim[i] = false;
    motor[i]->moveTo(alvo);
}

// Volta ate encostar no fim de curso inicial (vai um pouco alem do zero para achar)
void voltarZero(int i){ irPara(i, -TOLERANCIA); }

void mudarEstado(EstadoAtualMotores novo){
    estadoatual = novo;
    inicioEstado = millis();
    Serial.print("-> "); Serial.println(NOME_ESTADO[novo]);
}

void esperarPouso(){
    inicioPouso = 0;
    mudarEstado(ATERRISSAGEM);
    Serial.println("Aguardando pouso...");
}

void emergencia(const char *motivo){
    acionarDepois = false;
    for (int i = 0; i < NUM_MOTORES; i++){ pararJa(i); zerado[i] = false; }
    Serial.print("PARADA: "); Serial.println(motivo);
    if (estadoatual != EMER_STT) mudarEstado(EMER_STT);
    Serial.println("Corrija a causa e digite 'rearmar', depois 'zu'");
}

bool voltou(int i){                     // confere se voltarZero() achou a chave
    if (bateuIni[i]) return true;
    emergencia("nao achou o fim de curso inicial (perdeu passos?)");
    Serial.print("  motor: "); Serial.println(CFG[i].nome);
    return false;
}

void lerEntradas(){
    unsigned long agora = millis();
    for (int e = 0; e < NUM_ENTRADAS; e++){
        bool lida = digitalRead(ENTRADAS[e].pino) == ACIONADO;
        if (lida == entradaAtiva[e]) entradaMudou[e] = agora;
        else if (agora - entradaMudou[e] >= TEMPO_FILTRO){
            entradaAtiva[e] = lida;
            entradaMudou[e] = agora;
        }
    }
}

// Roda em todos os ciclos e em todos os estados
void vigiarFinsDeCurso(){
    for (int i = 0; i < NUM_MOTORES; i++){
        long falta = motor[i]->distanceToGo();
        long pos = motor[i]->currentPosition();

        if (falta < 0 && entradaAtiva[CFG[i].ini]){
            pararJa(i);
            bateuIni[i] = true;
            if (estadoatual == ZERAMENTO) motor[i]->setCurrentPosition(0);
            else if (zerado[i]){
                if (pos > TOLERANCIA){ emergencia("fim de curso inicial acionou cedo demais"); return; }
                motor[i]->setCurrentPosition(0);
            }
        }
        if (falta > 0 && CFG[i].fim != NENHUMA && entradaAtiva[CFG[i].fim]){
            pararJa(i);
            bateuFim[i] = true;
            bool ehZ = (i == M_Z1 || i == M_Z2);
            if (ehZ && zerado[i] && pos < Z_TOPO - TOLERANCIA){
                emergencia("fim de curso de cima do Z acionou cedo demais"); return;
            }
        }
    }
    // A pinca X so para quando os DOIS lados tocam: ate la, um lado empurra o drone ao centro
    if (entradaAtiva[X1_TOQUE] && entradaAtiva[X2_TOQUE] &&
        (motor[M_X1]->distanceToGo() > 0 || motor[M_X2]->distanceToGo() > 0)){
        pararJa(M_X1); pararJa(M_X2);
        bateuFim[M_X1] = bateuFim[M_X2] = true;
    }
}

//==================== ZERAMENTO =============================================
// Ordem segura: primeiro recolhe a garra, so depois mexe no elevador
const int GRUPOS[][2] = {
    {M_AVANCO, M_AVANCO}, {M_GARRA, M_GARRA}, {M_Z1, M_Z2},
    {M_E1, M_E2}, {M_Y1, M_Y2}, {M_X1, M_X2}
};
const int NUM_GRUPOS = 6;
const uint8_t Z_TUDO = 0x3F, Z_SO_Z = 0x05, Z_SO_Y = 0x18, Z_SO_X = 0x20;

uint8_t gruposPedidos = 0;
int grupoAtual = 0, faseZero = 0;

void comecarZeramento(uint8_t grupos){
    if ((grupos & 0x02) && garraOcupada){
        Serial.println("Zerar ABRE a garra. Confira se nao ha bateria nela e digite 'vazia'");
        return;
    }
    gruposPedidos = grupos; grupoAtual = 0; faseZero = 0;
    ligarMotores(true);
    mudarEstado(ZERAMENTO);
}

void executarZeramento(){
    if (!parado()) return;
    while (grupoAtual < NUM_GRUPOS && !(gruposPedidos & (1 << grupoAtual))) grupoAtual++;
    if (grupoAtual >= NUM_GRUPOS){
        Serial.println("Zeramento concluido");
        mudarEstado(STAND_BY);
        if (acionarDepois){ acionarDepois = false; esperarPouso(); }
        return;
    }
    const int *g = GRUPOS[grupoAtual];
    if (faseZero == 0){                 // se ja esta na chave, sai dela
        for (int k = 0; k < 2; k++){
            zerado[g[k]] = false;
            if ((k == 0 || g[1] != g[0]) && entradaAtiva[CFG[g[k]].ini]) motor[g[k]]->move(RECUO);
        }
        faseZero = 1;
    } else if (faseZero == 1){          // procura a chave devagar
        for (int k = 0; k < 2; k++){
            int i = g[k];
            if (entradaAtiva[CFG[i].ini]){
                emergencia("fim de curso inicial preso ou motor invertido");
                Serial.print("  motor: "); Serial.println(CFG[i].nome);
                return;
            }
        }
        for (int k = 0; k < 2; k++){
            int i = g[k];
            motor[i]->setMaxSpeed(VEL_ZERAR);
            irPara(i, motor[i]->currentPosition() - CFG[i].curso - RECUO - TOLERANCIA);
        }
        faseZero = 2;
    } else {                            // conferiu
        for (int k = 0; k < 2; k++) motor[g[k]]->setMaxSpeed(VEL);
        for (int k = 0; k < 2; k++){
            if (!voltou(g[k])) return;
            zerado[g[k]] = true;
        }
        grupoAtual++; faseZero = 0;
    }
}

bool tudoEmCasa(){
    for (int i = 0; i < NUM_MOTORES; i++)
        if (!zerado[i] || motor[i]->currentPosition() != 0) return false;
    return true;
}

//==================== TROCA DA BATERIA ======================================
const AcaoTroca SEQUENCIA[] = {
    ABRIR, ESTENDER, FECHAR, RECOLHER,              // tira a bateria usada do drone
    IR_VELHA, ESTENDER, ABRIR, RECOLHER,            // guarda na baia vazia
    IR_NOVA, ESTENDER, FECHAR, RECOLHER,            // pega a carregada em outra baia
    IR_TOPO, ESTENDER, ABRIR, RECOLHER              // coloca no drone
};
const int NUM_PASSOS_TROCA = sizeof(SEQUENCIA) / sizeof(SEQUENCIA[0]);

int passoTroca = 0;
bool passoIniciado = false;
unsigned long fimMovimento = 0;

void moverZ(long alvo){ irPara(M_Z1, alvo); irPara(M_Z2, alvo); }

void iniciarPassoTroca(AcaoTroca a){
    switch (a){
        case ABRIR:    voltarZero(M_GARRA); break;
        case FECHAR:   garraOcupada = true; irPara(M_GARRA, CURSO_GARRA); break;
        case ESTENDER: irPara(M_AVANCO, CURSO_AVANCO); break;
        case RECOLHER: voltarZero(M_AVANCO); break;
        case IR_VELHA: moverZ(Z_BAIA[baiaVelha]); break;
        case IR_NOVA:  moverZ(Z_BAIA[baiaNova]); break;
        case IR_TOPO:  moverZ(Z_TOPO); break;
    }
}

void executarTroca(){
    AcaoTroca a = SEQUENCIA[passoTroca];
    if (!passoIniciado){
        iniciarPassoTroca(a);
        passoIniciado = true;
        fimMovimento = 0;
        return;
    }
    if (!parado()) return;
    if (fimMovimento == 0){ fimMovimento = millis() | 1; return; }
    if (millis() - fimMovimento < PAUSA_TROCA) return;

    if (a == ABRIR && !voltou(M_GARRA)) return;
    if (a == RECOLHER && !voltou(M_AVANCO)) return;
    if (a == ABRIR) garraOcupada = false;
    if (passoTroca == 6) baia[baiaVelha] = CARREGANDO;      // soltou a usada
    if (passoTroca == 10) baia[baiaNova] = VAZIA;           // pegou a carregada

    passoIniciado = false;
    if (++passoTroca >= NUM_PASSOS_TROCA){
        moverZ(-TOLERANCIA);
        mudarEstado(RETORNO_Z);
    }
}

bool escolherBaias(){
    baiaVelha = baiaNova = -1;
    for (int b = 0; b < NUM_BAIAS; b++){
        if (baia[b] == VAZIA && baiaVelha < 0) baiaVelha = b;
        if (baia[b] == CARREGADA && baiaNova < 0) baiaNova = b;
    }
    return baiaVelha >= 0 && baiaNova >= 0;
}

//==================== COMANDOS ==============================================
void mostrarStatus(){
    Serial.print("Estado: "); Serial.println(NOME_ESTADO[estadoatual]);
    for (int i = 0; i < NUM_MOTORES; i++){
        Serial.print("  "); Serial.print(CFG[i].nome); Serial.print(": ");
        Serial.print(motor[i]->currentPosition());
        Serial.println(zerado[i] ? "" : "  (nao zerado)");
    }
    for (int e = 0; e < NUM_ENTRADAS; e++){
        Serial.print("  "); Serial.print(ENTRADAS[e].nome);
        Serial.println(entradaAtiva[e] ? ": ACIONADO" : ": -");
    }
    for (int b = 0; b < NUM_BAIAS; b++){
        Serial.print("  Baia "); Serial.print(b + 1); Serial.print(": ");
        Serial.println(baiasConferidas ? NOME_BAIA[baia[b]] : "nao conferida");
    }
    Serial.println(garraOcupada ? "  Garra: ocupada ou nao conferida" : "  Garra: vazia");
}

void ajuda(){
    Serial.println("atv = iniciar (zera sozinho se precisar) | esc = parar com rampa | emr = emergencia | rearmar");
    Serial.println("zu = zerar tudo | zx, zy, zz = zerar um eixo | st = status | solta = desliga motores");
    Serial.println("vazia = confirma garra vazia | drv = testa drivers");
    Serial.println("cheia 1 = bateria carregada esta na baia 1 (embaixo) e a outra vazia | cheia 2 = em cima");
    Serial.println("ok 1 = a bateria da baia 1 terminou de carregar");
    Serial.println("mover em passos: mx, my, me (empurrador), mz, mg (garra), mv (avanco). Ex: mz 500");
}

void moverManual(char eixo, long passos){
    int a, b;
    switch (eixo){
        case 'x': a = M_X1; b = M_X2; break;
        case 'y': a = M_Y1; b = M_Y2; break;
        case 'e': a = M_E1; b = M_E2; break;
        case 'z': a = M_Z1; b = M_Z2; break;
        case 'g': a = b = M_GARRA; break;
        case 'v': a = b = M_AVANCO; break;
        default: Serial.println("eixo desconhecido"); return;
    }
    if (eixo == 'z' && !entradaAtiva[AVANCO_INI]){
        Serial.println("Recolha o avanco da garra antes de mover o Z"); return;
    }
    if (!ligados) ligarMotores(true);
    for (int k = 0; k < (a == b ? 1 : 2); k++){
        int i = k ? b : a;
        long alvo = motor[i]->currentPosition() + passos;
        if (zerado[i]) alvo = constrain(alvo, 0L, CFG[i].curso);
        irPara(i, alvo);
    }
}

bool iniciarDrivers();

void executarComando(char *c){
    // Emergencia vale em qualquer estado
    if (!strcmp(c, "emr")){ emergencia("comando emr"); return; }
    if (!strcmp(c, "st")){ mostrarStatus(); return; }

    if (!strcmp(c, "rearmar")){
        if (estadoatual != EMER_STT) Serial.println("Nao esta em emergencia");
        else if (entradaAtiva[BOTAO_EMER]) Serial.println("Solte o botao de emergencia primeiro");
        else mudarEstado(STAND_BY);
        return;
    }
    if (!strcmp(c, "esc")){
        if (estadoatual == EMER_STT){ Serial.println("Use 'rearmar'"); return; }
        acionarDepois = false;
        for (int i = 0; i < NUM_MOTORES; i++) motor[i]->stop();
        mudarEstado(STOP);
        return;
    }
    if (!strncmp(c, "ok ", 3)){
        int b = atoi(c + 3) - 1;
        if (b < 0 || b >= NUM_BAIAS || baia[b] != CARREGANDO) Serial.println("Essa baia nao esta carregando");
        else { baia[b] = CARREGADA; Serial.println("Baia marcada como carregada"); }
        return;
    }

    // Daqui para baixo, so parado e em STAND_BY
    if (estadoatual != STAND_BY || !parado()){ Serial.println("Nao eh possivel agora"); return; }

    if (!strcmp(c, "vazia")){ garraOcupada = false; Serial.println("Garra vazia confirmada"); }
    else if (!strcmp(c, "cheia 1") || !strcmp(c, "cheia 2")){
        int cheia = c[6] - '1';
        for (int b = 0; b < NUM_BAIAS; b++) baia[b] = (b == cheia) ? CARREGADA : VAZIA;
        baiasConferidas = true;
        Serial.println(cheia == 0 ? "Carregada embaixo, vazia em cima" : "Carregada em cima, vazia embaixo");
    }
    else if (!strcmp(c, "solta")){ ligarMotores(false); Serial.println("Motores soltos, precisa zerar de novo"); }
    else if (!strcmp(c, "drv")) driversOk = iniciarDrivers();
    else if (!strcmp(c, "ajuda")) ajuda();
    else if (!driversOk) Serial.println("Drivers com problema. Confira a alimentacao e digite 'drv'");
    else if (!strcmp(c, "atv")){
        if (!baiasConferidas) Serial.println("Informe onde esta a bateria carregada: 'cheia 1' ou 'cheia 2'");
        else if (!escolherBaias()) Serial.println("Precisa de uma baia vazia e uma carregada (veja 'st')");
        else if (tudoEmCasa()) esperarPouso();
        else {                          // zera sozinho e depois espera o pouso
            comecarZeramento(Z_TUDO);
            acionarDepois = (estadoatual == ZERAMENTO);
        }
    }
    else if (!strcmp(c, "zu")) comecarZeramento(Z_TUDO);
    else if (!strcmp(c, "zx")) comecarZeramento(Z_SO_X);
    else if (!strcmp(c, "zy")) comecarZeramento(Z_SO_Y);
    else if (!strcmp(c, "zz")) comecarZeramento(Z_SO_Z);
    else if (c[0] == 'm' && c[1] && c[2] == ' ') moverManual(c[1], atol(c + 3));
    else Serial.println("comando desconhecido (digite 'ajuda')");
}

// Le a serial letra por letra, sem travar os motores
void lerSerial(){
    static char linha[32];
    static uint8_t n = 0;
    while (Serial.available()){
        char ch = Serial.read();
        if (ch == '\n' || ch == '\r'){
            linha[n] = 0;
            if (n) executarComando(linha);
            n = 0;
        } else if (n < sizeof(linha) - 1){
            linha[n++] = tolower(ch);
        }
    }
}

//==================== DRIVERS EZ2209 ========================================
TMC2209Stepper *driver[NUM_MOTORES];

bool iniciarDrivers(){
    bool ok = true;
    for (int i = 0; i < NUM_MOTORES; i++){
        TMC2209Stepper &d = *driver[i];
        d.beginSerial(19200);
        d.pdn_disable(true);            // pino usado como UART
        d.mstep_reg_select(true);       // micropasso definido aqui, nao por jumper
        d.I_scale_analog(false);
        d.toff(4);
        d.blank_time(24);
        d.rms_current(CORRENTE_RMS, CORRENTE_PARADO);
        d.microsteps(MICROPASSOS == 1 ? 0 : MICROPASSOS);
        d.intpol(true);                 // suaviza o passo completo
        d.en_spreadCycle(true);         // prioriza torque em vez de silencio
        if (d.test_connection() != 0){
            ok = false;
            Serial.print("Driver sem resposta: "); Serial.println(CFG[i].nome);
        }
    }
    Serial.println(ok ? "10 drivers OK" : "Confira alimentacao dos motores e encaixe dos drivers");
    return ok;
}

//==================== SETUP =================================================
void setup(){
    for (int i = 0; i < NUM_MOTORES; i++){
        pinMode(CFG[i].en, OUTPUT);
        digitalWrite(CFG[i].en, HIGH);  // motores desligados ate tudo estar pronto
        motor[i] = new AccelStepper(AccelStepper::DRIVER, CFG[i].step, CFG[i].dir);
        motor[i]->setPinsInverted(CFG[i].inverte, false, false);
        motor[i]->setMaxSpeed(VEL);
        motor[i]->setAcceleration(ACEL);
        motor[i]->setMinPulseWidth(3);
        driver[i] = new TMC2209Stepper(CFG[i].uart, CFG[i].uart, 0.11f, 0);
    }
    for (uint32_t p : PINOS_COOLER){ pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    for (int e = 0; e < NUM_ENTRADAS; e++){
        pinMode(ENTRADAS[e].pino, INPUT_PULLUP);
        entradaAtiva[e] = digitalRead(ENTRADAS[e].pino) == ACIONADO;
    }

    Serial.begin(115200);
    delay(2000);                        // tempo para o USB conectar
    Serial.println("WhiteBoat V6 - Octopus MAX EZ");
    driversOk = iniciarDrivers();
    ajuda();
    Serial.println("Antes de comecar: confira a garra ('vazia') e as baias ('cheia 1' ou 'cheia 2')");
}

//==================== LOOP ==================================================
void loop(){
    lerEntradas();
    vigiarFinsDeCurso();
    if (entradaAtiva[BOTAO_EMER] && estadoatual != EMER_STT) emergencia("botao de emergencia");
    lerSerial();

    switch (estadoatual){
        case STAND_BY:
        case EMER_STT:
            break;

        case ZERAMENTO:
            executarZeramento();
            break;

        case ATERRISSAGEM:
            if (!entradaAtiva[POUSO]) inicioPouso = 0;
            else if (inicioPouso == 0) inicioPouso = millis() | 1;
            else if (millis() - inicioPouso >= TEMPO_POUSO){
                Serial.println("Drone pousou");
                irPara(M_Y1, CURSO_Y); irPara(M_Y2, CURSO_Y);
                irPara(M_X1, CURSO_X); irPara(M_X2, CURSO_X);
                mudarEstado(HUNT);
            }
            break;

        case HUNT:                      // so segue com Y E X confirmados
            if (!parado()) break;
            if (!bateuFim[M_Y1]) emergencia("Y chegou ao final sem encontrar o drone");
            else if (!bateuFim[M_X1]) emergencia("a pinca X fechou sem encontrar o drone");
            else { moverZ(Z_TOPO); mudarEstado(MOVENDO_Z); }
            break;

        case MOVENDO_Z:
            if (!parado()) break;
            passoTroca = 0; passoIniciado = false;
            mudarEstado(TROCA_BATERIA);
            break;

        case TROCA_BATERIA:
            executarTroca();
            break;

        case RETORNO_Z:
            if (!parado()) break;
            if (!voltou(M_Z1) || !voltou(M_Z2)) break;
            voltarZero(M_Y1); voltarZero(M_Y2);
            irPara(M_E1, CURSO_YEMP); irPara(M_E2, CURSO_YEMP);
            mudarEstado(RETORNO_Y);
            break;

        case RETORNO_Y:
            if (!parado()) break;
            if (!voltou(M_Y1) || !voltou(M_Y2)) break;
            voltarZero(M_X1); voltarZero(M_X2);
            voltarZero(M_E1); voltarZero(M_E2);
            mudarEstado(EXPANSAO_X);
            break;

        case EXPANSAO_X:
            if (!parado()) break;
            if (!voltou(M_X1) || !voltou(M_X2) || !voltou(M_E1) || !voltou(M_E2)) break;
            Serial.println("Troca concluida, drone liberado");
            mudarEstado(STAND_BY);
            break;

        case STOP:                      // espera a rampa do 'esc' terminar
            if (!parado()) break;
            for (int i = 0; i < NUM_MOTORES; i++) motor[i]->setMaxSpeed(VEL);
            mudarEstado(STAND_BY);
            break;
    }

    for (int i = 0; i < NUM_MOTORES; i++) motor[i]->run();
}