#ifndef Control_h
#define Control_h

bool CheckLimit = true;
bool LimitFT = false;

#define TWO_PI 6.283185307179586476925286766559

// Parametri del motore
#define La (180*pow(10, -6))  // [H]
#define Ra 4.09               // [Ohm]
#define MotorVin 12           // [V]

#define GearRed 152
#define EncoderPpr 1024                 // Pulse per revolution dell'encoder
#define MotorPpr (EncoderPpr * GearRed) // Pulse per revolution a valle del riduttore
#define EncoderQuad (MotorPpr * 4)      // L'encoder in quadratura conta 4 fronti per ogni pulse

#define RotorInertia 3.8  // [gcm^2]
#define TorqueK 16        // [mNm/A] 
#define MechTimeK 6       // [ms]

#define J (RotorInertia * pow(10, -7))    // [KgM^2]
#define Km (TorqueK * pow(10, -3) )       // [Nm/A]
#define TauMech (MechTimeK * pow(10, -3)) // [s]
#define b (J/TauMech)                     // [Nm^2/OhmA^2] or [KgM^2/us]

// Costanti di conversione per le varie unità di misura
#define RadToRpm (60/TWO_PI)
#define RpmToRad (TWO_PI/60)
#define RadToTurn ( (180/(TWO_PI/2)) / 360 )
#define TurnToRad (1/RadToTurn)
#define RadPerCount (TWO_PI/(EncoderPpr*4) )

// Tempo utilizzato per la discretizzazione delle equazioni
#define Ts pow(10, -6)

// Variabili utilizzate per la lettura di corrente
#define ArraySize 50     // Dimensione dell'array per il calcolo del valore medio di corrente
float ArrayCur[ArraySize];  // Definizione dell'array
int i = 0;                // Contatore utilizzato per scorrere l'array
float Current = 0;
float AvgCur = 0;

// Struttura che contiene tutti i dati necessari per i regolatori PID
struct Reg {
  float Tau, Kp, Kd, Ti, Sat, In, InPrec, Out, OutPrec;
};

// Costanti di tempo dei regolatori
float TauPos = 0.2;
float TauVel = 0.002;
float CurTau = 0.0001;

// Valori di saturazione delle variabili dei regolatori 
#define SpeedSat (6000*RpmToRad)
#define CurSat 0.4
#define VoltSat 11


// Variabili utilizzate per come riferimento o output funzionamento del controllo
double Setpoint, Output;

// Variabili utilizzate nella fase di test per aver traccia delle richieste dei vari regolatori
double CurRef,SpeedRef = 0;

// Variabile utilizzata per attivare o meno il controllo
bool RegEnable = false;



// Funzione che inizializza il contatore in quadratura
void activateCNT_TC0() {

  REG_PMC_PCER0 = (1 << 27);  // Attivazione del clock per TC0

  // Selezione di XC0 come fonte di clock e impostazione in captrue mode del contatore
  // Riga di codice che inizializza il contatore ad un fronte di salita del pin A6
  REG_TC0_CMR0 = (1 << 0) | (1 << 2) | (1 << 8) | (1 << 10);
  //REG_TC0_CMR0 = 5;  // Riga di codice che non ha il reset del counter

  // Attivazione del contatore dell'encoder in quadratura in position measure mode senza filtri
  REG_TC0_BMR = (1 << 8) | (1 << 9) | (1 << 12) | (1 << 13);

  // Attivazione del clock (CLKEN=1) e reset del counter (SWTRG=1)
  // SWTRG = 1 è necessario per attivare il clock
  REG_TC0_CCR0 = 5;
}

// Funzione utilizzata per calcolare il valore della velocità del motore
float SpeedCalc(unsigned long dt, int PulseCnt, int CntPrev) {
  int DeltaCnt = PulseCnt - CntPrev;
  float DeltaThetaMis = DeltaCnt * RadPerCount;

  float SpeedRad = (DeltaThetaMis / (dt) ) * 1000;
  SpeedRad = ((TWO_PI * DeltaCnt) / (EncoderQuad * dt) * 1000);
  return SpeedRad;
}



// Funzione utilizzata per stampare sul monitor e plotter seriale 
void MonitorSeriale( float Giri, int PwmValue, float SpeedRpm) {

  //Monitor seriale
  Serial.print("\tSetpoint:");
  Serial.print(Setpoint, 3);
  Serial.print("\tGiri:");
  Serial.print(Giri, 3);
  Serial.print("\tPwmValue:");
  Serial.print(PwmValue);
  Serial.print("\tSpeed in rpm:");
  Serial.println(SpeedRpm, 4);

}
#endif