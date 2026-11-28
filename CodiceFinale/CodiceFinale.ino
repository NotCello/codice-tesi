#include "Control.h"

// Pin per comandare il motore tramite motor shied (modulo A)
#define CurrentPin A0    // non utilizzato per questo codice
#define BrakePin 9       // HIGH -> blocca l'alimetaziobe al motore
#define PwmPin 3         // 0 -> 255
#define DirectionPin 12  //HIGH -> CW - LOW -> CCW
// Pin utilizzati per leggere e l'encoder
#define EncPinA 2
#define EncPinB 13
#define HomingPin A6
// Pin utilizzati per il pulsante di cambio stato
#define ButtonPin 6
#define ButtonDelay 50  // Delay in ms inserito per evitare di campionare le fluttuazioni che seguono la pressione del pulsante
// Pin utilizzati per i finecorsa
#define FineCorsaIn 10
#define FineCorsaOut 5
#define EmergencyPin 7
//Pin utilizzati per accendere i led 
#define OpenedLed 53
#define ReachedLed 51
#define ClosedLed 49

//Utilizzo di maschere per i pin dell'encoder
const unsigned int mask_EncPinA = digitalPinToBitMask(EncPinA);
const unsigned int mask_EncPinB = digitalPinToBitMask(EncPinB);

//Variabili per determinare la posizione di cmano chiusa/aperta
#define ManoChiusa 3
#define ManoAperta 0.01  
// Oss non imposto = 0 per problemi con divisione per 0 e per scostarsi dal finecorsa

//Variabile utilizzata per comandare il ponte H tramite Pwm e delimitarne i limiti
int PwmMax = 255;
#define PwmMin 3
#define PwmHoming 10
int PwmValue = 0;
#define ErrorLimit 0.5
#define PwmLimit 5
//bool CheckLimit = true;
#define CurPresa 0.2

//Variabile utilizzate durante le prove per plottare su monitor seriale nuovi valori solo quando il motore è in movimento
float GiriPrev = 0;

//Variabile utilizzata per decidere se aprire o chiudere la Mano
bool HandState = false;  //False = Mano pronta per essere aperta o mano in apertura
                         //True = Mano pronta per essere chiusa o mano in chiusura
//Variabili utilizzate per definire la traiettoria nei transitori di chiusura e apertura
bool TrajClosing = false;
bool TrajOpening = false;

//Variabili utilizzate per temporizzare il codice
unsigned long t4, t3, t2, t1;
unsigned long dt = 0;

// Variabile utilizzata per verificare quando è stato raggiunta la destinazione o si è trovato un ostacolo
bool Reached = true;

// //Variabile utilizzata per capire quando viene raggiunta la distinazione per la prima volta (si resetta ogni volta che viene raggiunta la destinazione)
// bool ReachedFT = true;
 bool TrajFT = true;

// Variabili utilizzate per la lettura della velocità
int CntPrev = 0;               // Variabile utilizzata per conteggiare i pulse tra un intervallo e quello successivo
float SpeedRad, SpeedRpm = 0;  // Variabili utilizzate per contenere la misurazione di velocità

// Variabili utilizzate per la lettura di posizione
float Error = 0;
int PulseCnt = 0;
float Giri = 0;

//Erorre accettabile per determinare raggiunta la posizione finale 
#define Eps 0.1

// Intervalli in ms utilizzati per dare consistenza al codice
#define PrintTime 100      // Intervallo in ms tra una stampa seriale e la successiva
//#define ReachedTime 2000   // Intervallo in ms dopo il quale se l'Error è inferiore al valore determinato (Eps) il motore viene spento

#define TrajectoryTime 50  // Intervallo in ms tra un aumento/diminuzione di Trajectory
#define ClosingTime 2000  // Tempo richiesto per la chiusura della mano in ms
#define ClosingDelta (ManoChiusa - ManoAperta) / (ClosingTime / TrajectoryTime)
#define OpeningDelta ClosingDelta  // Delta di incremento/dcremento della traiettoria


void setup() {
  Serial.begin(115200);      // Inizializzazione della comunicazione seriale
  analogReadResolution(12);  // Determinazione della risoluzione dell'ADC a 12 bit

  // Inizializzazione dei pin per la lettura dell'encoder
  REG_PIOB_PDR = mask_EncPinA;    // Attivate peripheral function (disabilitate le funzioni di PIO)
  REG_PIOB_ABSR |= mask_EncPinA;  // Scelta peripheral option B
  REG_PIOB_PDR = mask_EncPinB;    // Attivate peripheral function (disabilitate le funzioni di PIO)
  REG_PIOB_ABSR |= mask_EncPinB;  // Scelta peripheral option B

  // Attivazione del clock per TC0
  activateCNT_TC0();

  // Dichichiarazione delle porte come Input/Output
  pinMode(CurrentPin, INPUT);
  pinMode(BrakePin, OUTPUT);
  pinMode(PwmPin, OUTPUT);
  pinMode(DirectionPin, OUTPUT);

  pinMode(ButtonPin, INPUT_PULLUP);
  pinMode(HomingPin, INPUT);
  pinMode(FineCorsaIn, INPUT_PULLUP);
  pinMode(FineCorsaOut, OUTPUT);

  pinMode(EmergencyPin, INPUT);
  //digitalWrite(EmergencyPin, LOW);
  attachInterrupt(digitalPinToInterrupt(EmergencyPin), Stop, RISING);

 pinMode (OpenedLed, OUTPUT);
 pinMode (ReachedLed, OUTPUT);
 pinMode (ClosedLed, OUTPUT);

  // Imposizione del valore basso per evitare indesiderati reset dell'encoder
  digitalWrite(FineCorsaOut, LOW);

  //Homing del setup
  Setpoint = homing();
}

float homing() {
  if (digitalRead(FineCorsaIn)) {
    //Serial.println("Mi porto al fine corsa:");
    digitalWrite(BrakePin, LOW);
    digitalWrite(DirectionPin, HIGH);
    analogWrite(PwmPin, PwmHoming);
    while (digitalRead(FineCorsaIn)) {
      delay(1);  //inserito altrimenti non si esce mai dal loop
    }

  } else {
    //Serial.print("Ero già al fine corsa\n:");
    analogWrite(PwmPin, 0);
  }

  ResetEncoder();    // Reset dell'encoder a valore 0
  RegEnable = true;  // Attivazione del controllo
  return ManoAperta;        // Iposizione del valore di partenza = 0 giri
}

void ResetEncoder() {
  digitalWrite(FineCorsaOut, HIGH);
  delay(10);
  digitalWrite(FineCorsaOut, LOW);
}

void loop() {

  dt = (millis() - t1);
  if (dt > (Ts * 1000)) {
    VarReading();
    t1 = millis();
  }

  if (digitalRead(ButtonPin) == 0) {
    Change();  // Imposizione dell'obiettivo da raggiungere in base allo stato precedente
  }

  if ((millis() - t2) > TrajectoryTime) {
    Setpoint = Trajectory(Setpoint);  // Creazione di una traiettoria a trapezio per evitare brusche risposte a seguito di ingressi a gradino
    t2 = millis();
  }

  if (RegEnable) {
    if ((millis() - t3) > (Ts * 1000)) {
      LedStatus(HandState, Reached);      // Segnalazione dello stato del sistema tramite led
      CheckReached(Giri, Error, AvgCur);  // Verifica di aver raggiunto la destinazione desiderata
      Output = Regulators(Setpoint, Giri, SpeedRad, AvgCur);
      PwmValue = MotorAct(Output);        // Calcolo del valore PWM da applicare al motore
      analogWrite(PwmPin, PwmValue);      // Azionamento del motore
      t3 = millis();
    }
  }

  //Stampa su monitor seriale (solo se sono passati almeno PrintTime ms e se il motore si è mosso)
  if (((millis() - t4) > PrintTime) && (Giri != GiriPrev)) {
    MonitorSeriale(Setpoint, Giri, Error, Output, PwmValue, Current, AvgCur, SpeedRpm);
    t4 = millis();
    GiriPrev = Giri;
  }
}

// Funzione che permette la corretta lettura delle variabili di Posizione, velocità e corrente
void VarReading() {
  // Lettura posizione
  PulseCnt = REG_TC0_CV0;                // Lettura dei ppr dell'encoder
  Giri = (float)PulseCnt / EncoderQuad;  // Conversione da ppr a giri del motore (a valle del riduttore)
  // Lettura velocità
  SpeedRad = SpeedCalc(dt, PulseCnt, CntPrev);
  SpeedRpm = SpeedRad * RadToRpm;
  CntPrev = PulseCnt;
  // Lettura della corrente
  Current = (((float)analogRead(CurrentPin) / 4095) * 2);
  AvgCur = AveregeCurrent(Current);  // Valore medio della corrente calcolato per evitare letture spurie

  Error = Setpoint - Giri;  // Errore utilizzato per test di funzionamento
}

// Funzione che permette di imporre il setopint di posizione desiderato
void Change() {
  // Se la mano è chiusa avvio l'apertura
  if (HandState == false) {
    //Serial.println("Apro");
    TrajOpening = true;
  } else {  // Se la mano è aperta avvio la chiusura
    //Serial.println("Chiudo");
    TrajClosing = true;
  }
  RegEnable = true;     // Azionamento del controllo 
  delay(ButtonDelay);   // Attesa per evitare di leggere le fluttuazioni del pulsante
  digitalWrite(BrakePin, LOW);
  Reached = false;      
  CheckLimit = false;
  LimitFT = true;

  // E' necessario sapere quanto tempo è passato dalla prima richiesta
  if (TrajFT) {
    t3 = millis();
    TrajFT = false;
  }
}

// Funzione che permette di creare una traiettoria a trapezio
double Trajectory(double Setpoint) {
  if (TrajOpening) {
    if (Setpoint > (ManoAperta + OpeningDelta)) {
      // Ogni TrajectoryTime ms se il set point != mano aperta, viene decrementato il setpoint attuale
      Setpoint -= OpeningDelta;
    } else {
      // set point = mano aperta
      Setpoint = 0.0;
      TrajOpening = false;
      TrajFT = true;
      CheckLimit = true;
    }
  } else if (TrajClosing) {
    if (Setpoint < (ManoChiusa - ClosingDelta)) {
      // Ogni TrajectoryTime ms se il set point != mano chiusa, viene incrementato il setpoint attuale
      Setpoint += ClosingDelta;
    } else {
      // set point = mano chiusa
      Setpoint = ManoChiusa;
      TrajClosing = false;
      TrajFT = true;
      CheckLimit = true;
    }
  }
  return Setpoint;
}

// Funzione che permette di accendere i led per monitorare lo stato del sistema
void LedStatus(bool HandState, bool Reached) {

  if(HandState == true) {
    // Mano aperta in chiusura
    digitalWrite(OpenedLed, HIGH);
    digitalWrite(ClosedLed, LOW);
  } else {
    // Mano chiusa o in apertura
    digitalWrite(ClosedLed, HIGH);
    digitalWrite(OpenedLed, LOW);
    }

    if (Reached) {
       digitalWrite(ReachedLed, HIGH);
    } else { digitalWrite(ReachedLed, LOW);}
}

// Funzione che verifica il corretto raggiungimento del setpoint richiesto
void CheckReached(float Giri, float Error, float Current) {
  // Se la mano è in apertura e l'errore è inferiore a epsilon
  if ( (HandState == false && ((-Eps <= (Giri / ManoAperta)) && ((Giri / ManoAperta) <= Eps)) ) || Current >= CurPresa ) {
      //Serial.println("Aperto");
      HandState = true;  // Mano pronta per essere chiusa
      Reached = true;
      //RegEnable = false;  // Interrompo il calcolo delle variabili del Pid
  }
  // Se la mano è in chiusura e l'errore è inferiore a epsilon
  if ( (HandState == true && ((-Eps <= (Giri / ManoChiusa) - 1) && ((Giri / ManoChiusa) - 1 <= Eps)) ) || Current >= CurPresa) {
      //Serial.println("Chiuso");
      HandState = false;  // Mano pronta per essere aperta
      Reached = true;
     // RegEnable = false;  // Interrompo il calcolo delle variabili del Pid
  }
}

// Funzione che determina il valore PWM da applicare al motore ricevuta l'uscita del regolaotre di corrente
int MotorAct(double out) {

  // Determinazione della direzione di rotazione
  if (out > 0) {
    digitalWrite(DirectionPin, LOW);
  } else {
    digitalWrite(DirectionPin, HIGH);
  }

  // Calcolo il valore PWM da fornire al motore
  int Pwm = map(fabs(out), 0, MotorVin, 0, PwmMax);

  // Imposizione della dinamica a bassa velocità se ci trova nei pressi della destinazione
  if ( (fabs(Error) < ErrorLimit) && CheckLimit ) {
    TauPos = 0.2;
    TauVel = 0.5;
    CurTau = 0.01;
    PwmMax = PwmLimit;
  } else {
    TauPos = 0.2;
    TauVel = 0.002;
    CurTau = 0.0001;
    PwmMax = 255;
  }

 if (Pwm < PwmMin) {
    Pwm = PwmMin;
  }

  return Pwm;
}

// Funzione che arresta immediatamente il motore qual'ora si raggiunga il finecorsa oltre alla posizione di mano completamente chiusa 
 void Stop() {
   analogWrite(PwmPin, 0);
   digitalWrite(BrakePin, HIGH);
   Serial.println("Emercency stop");
   while (1) {
     delay(1000);
   }
 }