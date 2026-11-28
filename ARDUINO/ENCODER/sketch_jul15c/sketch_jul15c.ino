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
//unsigned long dt = 0;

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
#define PrintTime 100  // Intervallo in ms tra una stampa seriale e la successiva
//#define ReachedTime 2000   // Intervallo in ms dopo il quale se l'Error è inferiore al valore determinato (Eps) il motore viene spento

#define TrajectoryTime 50  // Intervallo in ms tra un aumento/diminuzione di Trajectory
#define ClosingTime 2000   // Tempo richiesto per la chiusura della mano in ms
#define ClosingDelta (ManoChiusa - ManoAperta) / (ClosingTime / TrajectoryTime)
#define OpeningDelta ClosingDelta  // Delta di incremento/dcremento della traiettoria

volatile long pos = 0;

int frequency = 100000;

// Calcola il periodo in microsecondi
int period = 1000000 / frequency;



void setup() {
  Serial.begin(115200);  // Inizializzazione della comunicazione seriale

  // Inizializzazione dei pin per la lettura dell'encoder
  REG_PIOB_PDR = mask_EncPinA;    // Attivate peripheral function (disabilitate le funzioni di PIO)
  REG_PIOB_ABSR |= mask_EncPinA;  // Scelta peripheral option B
  REG_PIOB_PDR = mask_EncPinB;    // Attivate peripheral function (disabilitate le funzioni di PIO)
  REG_PIOB_ABSR |= mask_EncPinB;  // Scelta peripheral option B

  // Attivazione del clock per TC0
  activateCNT_TC0();

  pinMode(EncPinA, INPUT_PULLUP);
  pinMode(EncPinB, INPUT_PULLUP);
  pinMode(PwmPin, OUTPUT);

  // encoder pin on interrupt 0 (pin 2)
 // attachInterrupt(0, doEncoderA, CHANGE);
  // encoder pin on interrupt 1 (pin 3)
  //attachInterrupt(1, doEncoderB, CHANGE);
}

unsigned long dt, dt1;

void loop() {
  dt = micros() - t1;
  if (dt > 50) {
   // Serial.println("1");
    VarReading();
    t1 = micros();
  }
  if ((micros() - t2) > 50) {
    //Serial.println("2");
    int d = 125;
    int dutyCycle= 70;//= map(d, 0, 256, 0, 100);
    // Calcola il tempo di accensione in microsecondi
    int onTime = (period * dutyCycle) / 100;

    // Calcola il tempo di spegnimento in microsecondi
    int offTime = period - onTime;


    //   Genera il segnale PWM
    digitalWrite(PwmPin, HIGH);
    delayMicroseconds(onTime);
    digitalWrite(PwmPin, LOW);
    delayMicroseconds(offTime);
    /*PwmValue = 10;        // Calcolo del valore PWM da applicare al motore
    analogWrite(PwmPin, PwmValue);      // Azionamento del motore
    t3 = millis();*/
    t2=micros();
  }

  //MonitorSeriale(Giri, PwmValue, SpeedRpm);
  //Stampa su monitor seriale (solo se sono passati almeno PrintTime ms e se il motore si è mosso)
  /*if (((millis() - t4) > PrintTime) && (Giri != GiriPrev)) {
    MonitorSeriale(Giri, PwmValue, SpeedRpm);
    t4 = millis();
    GiriPrev = Giri;
  }*/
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

// Funzione utilizzata per calcolare il valore medio di corrente assorbita
float AveregeCurrent(float Current) {

  // Riempimento dell'array con i valori di corrente
  ArrayCur[i] = Current;
  if (i < (ArraySize - 1)) {
    i++;
  } else {
    i = 0;
  }

  float AvgCur = 0;
  //Somma di tutti i valori presenti nell'array
  for (int j = 0; j < ArraySize; j++) {
    AvgCur += ArrayCur[j];
  }
  AvgCur /= ArraySize;  // Valore medio all'interno dell'array

  return AvgCur;
}