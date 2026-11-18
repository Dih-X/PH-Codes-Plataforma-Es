#include <AccelStepper.h>   //100% FUNCIONAL - (25/8/26)

// -------------------- PINOS ---------------------

const int X_STEP_Pin = 2;
const int X_DIR_Pin = 5;

const int Z_STEP_Pin = 4;
const int Z_DIR_Pin = 7;

const int pinoEnable = 8;

const int botaoStart = A2;
const int botaoStop = A0;

AccelStepper motorX(AccelStepper::DRIVER, X_STEP_Pin, X_DIR_Pin);  //AccelStepper::DRIVER
AccelStepper motorZ(AccelStepper::DRIVER, Z_STEP_Pin, Z_DIR_Pin); //

enum Estado {
  IDLE,
  SUBIR,
  HOLD,
  DESCER,
  STOP_EMERGENCE,
};

Estado estado = IDLE;

// ------------------- CONFIGs ---------------------

const float VEL_MAX = 800.0;
const float ACEL = 400.0;

long passosX = 13100;  //dist. movimento -- 200 passos = 1 volta //140
long passosZ = 13100;

unsigned long tempoEsperaZ = 0;

String comando = "";

// -------------------------------------------------

void MoverMotor() {

  motorX.moveTo(passosX);
  motorZ.moveTo(passosZ);

  estado = SUBIR;
}

void Descer(){
  motorX.moveTo(0);
  motorZ.moveTo(0);

  estado = DESCER;
}

void EmerStopp() {
  estado = STOP_EMERGENCE;
}

void Retorno(){
  motorX.moveTo(0);
  motorZ.moveTo(0);
  estado = IDLE;
}

// -------------------------------------------------

void setup() {
  pinMode(pinoEnable, OUTPUT);
  digitalWrite(pinoEnable, LOW);

  Serial.begin(9600);

  pinMode(botaoStart, INPUT_PULLUP);
  pinMode(botaoStop, INPUT_PULLUP);

  //--------------------------------------------------------------
  //inverte a direcao usando AccelStepper
  motorX.setPinsInverted(true, false, true);      //Para cima ->
  //motorX.setPinsInverted(false, true, false);   //Para baixo <-
  //--------------------------------------------------------------
  motorZ.setPinsInverted(true, false, true);      //Para cima ->
  //motorZ.setPinsInverted(false, true, false);   //Para baixo <-
  //--------------------------------------------------------------

  motorX.setMaxSpeed(VEL_MAX);
  motorX.setAcceleration(ACEL);
  motorZ.setMaxSpeed(VEL_MAX);
  motorZ.setAcceleration(ACEL);

  ////
  motorX.setCurrentPosition(0);
  motorZ.setCurrentPosition(0);
  ////

  Serial.println("=============================");
  Serial.println(" | Digite ATV para acionar | ");
  Serial.println(" | Digite DSC para voltar  | ");
  Serial.println(" | Digite EMR para parar   | ");
  Serial.println("=============================");
}

// -------------------------------------------------

void loop() {
  if (Serial.available()) {
    comando = Serial.readStringUntil('\n');
    comando.trim();
    comando.toLowerCase();

    if (comando == "atv" && estado == IDLE) {                      // <-- Mover Motor (Pra cima)
      MoverMotor();
      Serial.println(" | SUBINDO...              |");

    } else if (comando == "atv" && estado != IDLE){
      Serial.println(" | ESPERE DESCER CMPLTMNT..|");
      
    } else if (comando == "dsc" && estado == HOLD){                // <-- Descer Motor
      Descer();
      Serial.println(" | DESCENDO...             |");
      
    } else if (comando == "dsc" && estado == STOP_EMERGENCE){      // <-- Descer Motor
      Descer();
      Serial.println(" | DESCENDO POS EMR...     |");
      
    } else if (comando == "dsc" && estado != HOLD){
      Serial.println(" | ESPERE O CICLO FNLZR... |");

    } else if (comando == "emr" && estado != IDLE) {               // <-- Parada de Emergencia do Motor
      EmerStopp();
      Serial.println(" | PARADA EMER...          |");

    } else if (comando == "emr" && estado == IDLE) {
      Serial.println(" | Motor ja esta parado... |");

    } else {
      Serial.println(" | comando desconhecido    |");
    }
  }

  // -------------------------------------------------

  switch (estado) {
    case IDLE:
      break;

    case SUBIR:
      if (motorX.distanceToGo() == 0 && motorZ.distanceToGo() == 0) {
        Serial.println("Motor X & Z subindo...");

        estado = HOLD;
      }

      break;
    case HOLD:
        //Serial.println("X & Z holdados... ");
      break;
    case DESCER:
      if (motorX.distanceToGo() == 0 && motorZ.distanceToGo() == 0) {
        Serial.println("X & Z descendo...");

        estado = IDLE;
      }

      break;
    case STOP_EMERGENCE:

      motorX.stop();
      motorZ.stop();
      //motorZ.moveTo(motorZ.currentPosition());

      if ((comando == "atv" || comando == "dsc") && estado == STOP_EMERGENCE){
        //delay(1000);
        Retorno();
        Serial.println(" | DESCENDO POS EMR CMD    |");
      }

      break;
  }

  motorX.run();
  motorZ.run();
  
}