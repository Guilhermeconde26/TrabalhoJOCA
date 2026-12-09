
// Rotina para acionar um pequeno motor CC a partir de um chopper de 4
// quadrantes com LM293, ler a posição/velocidade angular a partir de um encoder
// em quadratura e calcular o sinal de controle para controle da velocidade em
// malha fechada;
//
// UFOP, junho de 2026;
//
// VERSAO: SERVOMOTOR EM ESPACO DE ESTADOS (Trabalho Final, Etapa 2)
// x = [theta, w], modelo da bancada (tau = 58 ms), T = 20 ms:
//   Phi = [[1, 0,01692], [0, 0,7083]], Gamma = [0,2367; 22,39]
// Lei: u[k] = -K1 theta[k] - K2 w_hat[k] + KI v[k] (+ compensacao de zona morta)
//   v[k+1] = v[k] + e[k] (so fora da banda de 1 pulso)
//   polos: 0,658 +- j0,129 (sigma = 20, zeta = 0,9) e 0,2
// w_hat vem de um observador corrente (polos 0,2 e 0,25).
// Uso: abrir o monitor/SerialPlot a 38400, enviar 'f' (malha fechada) e
// 'r6.28' (uma volta) ou 's6.28' + 'S0' (onda quadrada entre 0 e 1 volta).
// Em malha fechada o potenciometro da a referencia entre -2pi e +2pi rad.

#include "HardwareSerial.h"
#include "TimerOne.h" // biblioteca para criar PWM mais avancado (já disponível nos arquivos)
#include <Arduino.h>

// Define uma macro que permite executar um trecho de código periodicamente a
// cada intervalo de tempo "t" milisegundos:
#define runEvery(t)                                                            \
  for (static uint16_t _lasttime;                                              \
       (uint16_t)((uint16_t)millis() - _lasttime) >= (t); _lasttime += (t))
#define runEveryus(t)                                                          \
  for (static uint16_t _lasttime;                                              \
       (uint16_t)((uint16_t)micros() - _lasttime) >= (t); _lasttime += (t))

//
// Pinos para acionar chopper (PWM):
#define MOTOR_PWM1 10   // Pino 1 do PWM
#define MOTOR_PWM2 9    // Pino 2 do PWM
#define PIN_POT A6      // Pino analogico para potenciometro
#define PINO1_ENCODER 2 // Define pino para sinal do encoder
#define PINO2_ENCODER 3 // Define outro pino para sinal do encoder

//************ DECLARACAO DE CONSTANTES / VARIAVEIS *********************
const unsigned Ts = 20e3; // Período de amostragem [us]
const float VMAX = 12;    // Tensão máxima de saida da ponte H [v];
uint16_t PWM_FREQ = 3000; // Frequencia do PWM [Hz] - Ajustado como 3kHz devido
                          // ao limite do L293

// Para o encoder:
const float ENC_RES = 32;    // Resolução do encoder
volatile long pulsosEncoder; // Pulsos acumudados do Encoder
volatile long encoderAnt;

// Variáveis para o motor:
bool MOTORLIGADO = true; // flag para ligar/desligar o motor
bool MA = true; // flag para colocar em malha aberta (true) ou fechada (false);

// Para criação de sinais de referencia
uint8_t tipo_entrada = 0; // 0: potenciometro; 1: constante; 2: onda quadrada;
                          // 3: rampa
uint32_t dt_ref =
    1000; // periodo entre mudanca de estado do sinal de referencia (1s)
float RAMPA = 5.0;       // inclinacao da rampa
float s = 5.0, S = -5.0; // patamares para onda quadrada
bool decresce = true;    // flag para criação de um sinal rampa
bool DIGITAL = false;    // flag para sinal de referencia digital ou analogico
                         // (potenciometro)

// Declarando variaveis para os sinais de interesse:
float r = 0.0;  // sinal de referencia inicial
float y1 = 0.0; // sinal de saida inicial (variavel controlada): velocidade
                // angular [rad/s]
float y2 = 0.0; // sinal medido: posicao angular [rad]

// Variáveis para o controlador:
// -----------------------------
// cond. inic. sinais de controle - u(k-1);
float u = 0.0, u_ant1 = 0.0, u_ant2 = 0.0;
// cond. inic. sinais de erro - e(k-1);
float e = 0.0, e_ant1 = 0.0, e_ant2 = 0.0;

// Estados do controlador em espaco de estados:
float v_int = 0.0;               // integrador do erro
float th_hat = 0.0, w_hat = 0.0; // estados estimados pelo observador

uint32_t tempo = 0, tempo_ant = 0;

// =================  ROTINA PARA O CONTROLADOR:
// ================================================= A princípio, basta mudar
// somente esta rotina para colocar o seu controlador

float controlador(float r, float y) {
  float u = 0.0; // sinal de controle
  //
  e = r - y; // calcula o erro
  //
  // Ganhos calculados no passo 4 da etapa 2 (e2_passo4_posicao.py)
  const float K1 = 1.3951;   // ganho da posicao [V/rad]
  const float K2 = 0.03852;  // ganho da velocidade [V/(rad/s)]
  const float KI = 0.2390;   // ganho do integrador [V/rad]
  const float VDZ = 1.6;     // compensacao da zona morta da ponte H [V]
  const float BANDA = 0.2;   // +-1 pulso de encoder [rad]
  // Modelo discreto (ZOH) e ganho do observador corrente:
  const float P12 = 0.01692, P22 = 0.7083;  // Phi = [[1, P12], [0, P22]]
  const float G1 = 0.2367, G2 = 22.39;      // Gamma = [G1; G2]
  const float L1 = 0.9294, L2 = 19.445;     // L (polos do erro em 0,2 e 0,25)
  //
  // Observador corrente: predicao com u[k-1] e correcao com a medida y = theta[k]
  float th_bar = th_hat + P12 * w_hat + G1 * u_ant1;
  float w_bar = P22 * w_hat + G2 * u_ant1;
  th_hat = th_bar + L1 * (y - th_bar);
  w_hat = w_bar + L2 * (y - th_bar);
  //
  // Realimentacao de estados com acao integral:
  u = -K1 * y - K2 * w_hat + KI * v_int;
  // Compensacao da zona morta e integrador so fora da banda de 1 pulso:
  if (e > BANDA) u += VDZ;
  else if (e < -BANDA) u -= VDZ;
  // Integrador so fora da banda de 1 pulso e com anti-windup (nao integra
  // quando o sinal de controle ja esta saturado no mesmo sentido do erro):
  bool satura = (u >= VMAX && e > 0) || (u <= -VMAX && e < 0);
  if ((e > BANDA || e < -BANDA) && !satura) v_int = v_int + e;
  //
  // Não se esqueça de saturar o sinal de controle
  u = (u > VMAX) ? VMAX : u;   // saturando o sinal de controle caso MAIOR que
                               // a tensao da fonte.
  u = (u < -VMAX) ? -VMAX : u; // saturando o sinal de controle caso MENOR
                               // que a tensao da fonte.
  // E não se esqueça de salvar os sisnais para a próxima iteração;
  e_ant2 = e_ant1;
  e_ant1 = e;
  u_ant1 = u;
  return u;
}

//--------
void inicializa_pwm(uint32_t freq) {
  digitalWrite(MOTOR_PWM1, LOW);
  digitalWrite(MOTOR_PWM2, LOW);
  Timer1.initialize(1e6 /
                    freq); // Configura timer do PWM (período em micro-segundos)
  Timer1.pwm(MOTOR_PWM1, 0); // Inicia PWM com ciclo de trabalho 0
  Timer1.pwm(MOTOR_PWM2, 0); // (no original era 1024 = 100%)
}

long map_float_long(float x, float in_min, float in_max, long out_min,
                    long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

double map_long_float(long x, long in_min, long in_max, double out_min,
                      double out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

float lePot() {
  // OBS.: Note que o LGT8F328P possui um conversor AD de 12 bits (4096,
  // enquanto o ATmega328P possui um conversor AD de 10 bits (1024).
  // Portanto, a leitura do potenciometro deve ser mapeada para o intervalo
  // desejado.
  float potVal;
  if (MA) { // Se malha aberta, mapeia para tensão de alimentação do motor
    // LGT8F328: A/D de 12 bits (0..4095)
    potVal = -map_long_float(analogRead(PIN_POT), 0, 4095, -VMAX, VMAX);
    //  Caso use arduino (10 bits):
    // potVal = map_long_float(analogRead(PIN_POT), 0, 1023, -VMAX, VMAX);
  } else { // Se malha fechada, mapeia para a referência do controlador
    // LGT8F328: A/D de 12 bits; referencia de posicao entre -2pi e +2pi rad
    potVal = -map_long_float(analogRead(PIN_POT), 0, 4095, -2 * PI, 2 * PI);
    //  Caso use arduino (10 bits):
    // potVal = map_long_float(analogRead(PIN_POT), 0, 1023, -2 * PI, 2 * PI);
  }
  return potVal;
}

// Calcula a velocidade de giro do motor em rad/s a partir dos pulsos do
// encoder.
// Copia o contador do encoder sem risco de ser interrompido no meio da leitura
// (variavel de 32 bits num microcontrolador de 8 bits):
long lePulsos() {
  noInterrupts();
  long p = pulsosEncoder;
  interrupts();
  return p;
}

float leVelocidade() {
  long encoderAgora = lePulsos();
  long delta = encoderAgora - encoderAnt;
  encoderAnt = encoderAgora;
  float v =
      2.0 * PI *
      (delta * 1e6 / (Ts * ENC_RES)); // retorna velocidade angular [rad/s]
  return v;
}

// Calcula a posicao angular do motor em rad a partir dos pulsos do encoder.
float lePosicao() {
  return lePulsos() * 2.0 * PI / ENC_RES; // retorna posicao angular [rad]
}

// Rotina para enviar os sinais cia comunicacao serial:
void enviaSerial() {
  Serial.print(r, 2);
  Serial.print(',');
  Serial.print(u, 2); // Sinal de controle ('tensao' alim. motor)
  Serial.print(',');
  Serial.print(y2, 3); // Sinal de saida (posicao angular [rad])

  // Descomente o codigo a seguir se quiser validar o período de amostragem:
  // Serial.print(',');
  // tempo = micros();
  // Serial.print(tempo - tempo_ant); // Sinal de saida (vel angular)
  // tempo_ant = tempo;

  Serial.println();
}

void Aciona_PWM(float saida) {
  if (saida < 0) { // aciona motor em um sentido
    Timer1.setPwmDuty(MOTOR_PWM1, 0);
    Timer1.setPwmDuty(MOTOR_PWM2, map_float_long(saida, 0, -VMAX, 1, 1024));
  } else { // aciona motor em um sentido
    Timer1.setPwmDuty(MOTOR_PWM1, map_float_long(saida, 0, VMAX, 1, 1024));
    Timer1.setPwmDuty(MOTOR_PWM2, 0);
  }
}

// Rotina para criar sinais de referencia:
// caso 1: sinal constante;
// caso 2: sinal na forma de uma onda quadrada;
// caso 3: sinal na forma de rampa;
void ajustaRef() {
  switch (tipo_entrada) {
  case 1:
    break;
  case 2: // ONDA QUADRADA
    r = (r == S) ? s : S;
    break;
  case 3: // RAMPA
    if ((r >= RAMPA) && (!decresce))
      decresce = 1;
    if ((r <= -RAMPA) && (decresce))
      decresce = 0;
    r = r + (decresce ? -10 : 10);
    break;
  }
}

long int lenumero(char caracter) {
  /*
     Função resonsável por interpredar o que é dígito enviado pela comunicação
     serial ao arduino e concatená-los maneira a formar um número inteiro.
   */
  long int valor = 0;
  int sinal = 1;
  while (caracter != 10) // enquanto não for um "ENTER"
  {
    caracter = Serial.read();
    if (caracter >= '0' &&
        caracter <= '9') // verifica se eh um digito entre 0 e 9
      valor = (valor * 10) + (caracter - '0'); // se sim, acumula valor
    else if (caracter == '-')
      sinal = -1;
    else // em caso de nao ser um numero ou simbolo de menos termina o valor
    {
      valor = valor * sinal; // seta a variavel valor com o valor acumulado
      break;
    }
  }
  return (valor);
}

void leSerial() // Rotina para receber cominicacao serial (ASCII) e tratar dados
                // recebidos
{
  // LEITURA DOS DADOS SERIAIS
  //
  if (Serial.available() > 0) {
    char ch = Serial.read();
    switch (ch) {
    case 'r':
      r = Serial.parseFloat(); // Caso valor passado comece com a letra r,  le o
                               // valor numerico depois de 'r' na variavel 'r';
      tipo_entrada = 1;        // ajusta sinal como valor constante
      break;
    case 'p':
      tipo_entrada = 0; // ajusta sinal como "potenciometro"
      break;
    case 's':                  // Caso valor passado comece com a letra s:
      s = Serial.parseFloat(); // le o valor numerico depois de 's' na variavel
                               // 's';
      tipo_entrada = 2; // ajusta sinal como "onda quadrada" (patamar inferior)
      break;
    case 'S':                  // Caso valor passado comece com a letra s:
      S = Serial.parseFloat(); // le o valor numerico depois de 'S' na variavel
                               // 'S';
      tipo_entrada = 2; // ajusta sinal como "onda quadrada" (patamar superior)
      break;
    case 't':                     // Caso valor passado comece com a letra t:
      dt_ref = Serial.parseInt(); // ajusta periodo entre mudança de estado do
                                  // sinal de referencia
      break;
    case 'a':    // Caso valor passado comece com a letra a:
      MA = true; // Coloca em malha aberta (referencia passa a ser sinal para o
                 // PWM)
      break;
    case 'f':     // Caso valor passado comece com a letra f:
      MA = false; // Coloca em malha fechada
      // reinicia controlador: integrador zerado, observador na posicao atual
      // a posicao atual passa a ser o zero (o motor pode ter girado muitas
      // voltas em malha aberta com o potenciometro antes do 'f'):
      noInterrupts();
      pulsosEncoder = 0;
      encoderAnt = 0;
      interrupts();
      v_int = 0.0; w_hat = 0.0; u_ant1 = 0.0; th_hat = 0.0;
      break;
    case 'l':             // Caso valor passado comece com a letra l:
      MOTORLIGADO = true; // Coloca motor no estado ligado
      break;
    case 'd':              // Caso valor passado comece com a letra d:
      MOTORLIGADO = false; // Coloca motor no estado DESligado
      break;
    } // Fim do switch
  } // Fim da leitura serial
}

void lidaInterrupcaoEncoder_1sentido() {
  pulsosEncoder++; // Incrementa os pulsos do encoder
}

void lidaInterrupcaoEncoder_2sentidos() {
  if (digitalRead(
          PINO2_ENCODER)) { // olha se outro sinal do encoder está em nível alto
    pulsosEncoder--;        // se nível alto incrementa os pulsos do encoder
  } else {                  // se estiver em nível baixo
    pulsosEncoder++;        // Decrementa os pulsos do encoder
  }
}

// ==============================================================================================

void setup() {
  // Serial.begin(9600); // Inicializa comunicacao serial
  Serial.begin(38400); // 115200 falhou na LGT (erro de baud ~2%); 38400 tem erro de 0,2%
  Serial.setTimeout(1); // Para leitura mais rápida.

  // Configuração dos pinos do potenciometro
  pinMode(PIN_POT, INPUT); // Configura pino do PWM como de saida
#if defined(__LGT8F__)
  analogReadResolution(12); // garante A/D de 12 bits (0..4095) em qualquer pacote LGT
#endif

  // Configuracao do PWM
  inicializa_pwm(PWM_FREQ); // Inicializa PWM com frequencia desejada

  // Configuracao do encoder
  pinMode(PINO1_ENCODER, INPUT_PULLUP);
  pinMode(PINO2_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PINO1_ENCODER),
                  lidaInterrupcaoEncoder_2sentidos,
                  RISING); // Configura interrupcao externa
}

void loop() {
  // A cada 30 milisegundos, olha se tem comunicacao serial chegando:
  runEvery(30) { leSerial(); }

  // A cada 'dt_ref' ms, muda (ajusta) o sinal de referencia
  runEvery(dt_ref) { ajustaRef(); }

  runEveryus(Ts) // Código do controlador: a cada: período de amostragem (Ts)
                 // milisegundos é executado
  {
    r = (tipo_entrada > 0) ? r : lePot(); // Le referencia (digital ou anal.)
    y1 = leVelocidade(); // velocidade angular [rad/s] (so monitoramento)
    y2 = lePosicao();    // posicao angular [rad] (variavel controlada)
    // Calculando a lei de controle  se MA = false (Malha Fechada)
    // Se em malha aberta, u = r.
    u = MA ? r : (controlador(r, y2));

    // Aciona o motor caso MOTORLIGADO = true:
    Aciona_PWM(MOTORLIGADO ? u : 0);
    enviaSerial(); // Evia sinais via comunicacao serial para o computador
                   // em (ASCII)
  }
}
