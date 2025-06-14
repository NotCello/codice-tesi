#ifndef Control_h 
#define Control_h 
 
bool CheckLimit = true; 
bool LimitFT = false; 
 
#define TWO_PI 6.283185307179586476925286766559 
// Parametri del motore 
#define La (180*pow(10, -6))  // [H] 
#define Ra 4.09               
#define MotorVin 12           
#define GearRed 152 
// [Ohm] 
// [V] 
#define EncoderPpr 1024                 
// Pulse per revolution dell'encoder 
#define MotorPpr (EncoderPpr * GearRed) // Pulse per revolution a valle del riduttore 
#define EncoderQuad (MotorPpr * 4)      
#define RotorInertia 3.8  // [gcm^2] 
#define TorqueK 16        
#define MechTimeK 6       
// [mNm/A]  
// [ms] 
// L'encoder in quadratura conta 4 fronti per ogni pulse 
#define J (RotorInertia * pow(10, -7))    // [KgM^2] 
#define Km (TorqueK * pow(10, -3) )       
// [Nm/A] 
#define TauMech (MechTimeK * pow(10, -3)) // [s] 
#define b (J/TauMech)                     
// [Nm^2/OhmA^2] or [KgM^2/us] 
// Costanti di conversione per le varie unitÃ  di misura 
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
int i = 0;                
float Current = 0; 
float AvgCur = 0; 
// Contatore utilizzato per scorrere l'array 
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
// Creazione dei vari regolatori PD e PI 
struct Reg PosReg = {TauPos, 1/TauPos, 0, 0, SpeedSat, 0, 0, 0, 0}; 
struct Reg SpeedReg = {CurTau*5, J/(TauVel*Km), 0, TauMech, CurSat, 0, 0, 0, 0}; 
struct Reg CurReg = {CurTau, La/CurTau , 0, La/Ra, VoltSat, 0, 0, 0, 0}; 
// Variabili utilizzate per come riferimento o output funzionamento del controllo 
double Setpoint, Output; 
// Variabili utilizzate nella fase di test per aver traccia delle richieste dei vari regolatori 
double CurRef,SpeedRef = 0; 
// Variabile utilizzata per attivare o meno il controllo 
bool RegEnable = false; 
double Regulators(double SetPoint, float Giri, float OmegaRad, float Current) { 
PosReg.In = (((SetPoint - Giri) * GearRed) * TurnToRad); 
// ANELLO DI POSIZIONE 
PosReg.Out = (PosReg.In * (PosReg.Kp + ((2 * PosReg.Kd) / Ts)) + PosReg.InPrec * (PosReg.Kp - ((2 * 
PosReg.Kd) / Ts)) - PosReg.OutPrec); 
if (PosReg.Out > PosReg.Sat) { 
PosReg.Out = PosReg.Sat; 
 
  
    PosReg.In = ((1 / (2 * PosReg.Kd + PosReg.Kp * Ts)) * (Ts * (PosReg.Out + PosReg.OutPrec) + 2 * PosReg.Kd 
* PosReg.InPrec)); 
  } else if (PosReg.Out < -PosReg.Sat) { 
    PosReg.Out = -PosReg.Sat; 
    PosReg.In = ((1 / (2 * PosReg.Kd + PosReg.Kp * Ts)) * (Ts * (PosReg.Out + PosReg.OutPrec) + 2 * PosReg.Kd 
* PosReg.InPrec)); 
  } 
  PosReg.OutPrec = PosReg.Out; 
  PosReg.InPrec = PosReg.In; 
 
  //ANELLO DI VELOCITA' 
  SpeedReg.In = (PosReg.Out - OmegaRad); 
  SpeedRef = PosReg.Out*RadToRpm; 
 
  SpeedReg.Out = (SpeedReg.In * SpeedReg.Kp * ((Ts / (2 * SpeedReg.Ti)) + 1) + SpeedReg.InPrec * 
SpeedReg.Kp * ((Ts / (2 * SpeedReg.Ti)) - 1) + SpeedReg.OutPrec); 
  if (SpeedReg.Out > SpeedReg.Sat) { 
    SpeedReg.Out = SpeedReg.Sat; 
    SpeedReg.In = (1 / (SpeedReg.Kp + Ts / (2 * SpeedReg.Ti)) * (SpeedReg.Out - SpeedReg.OutPrec - 
SpeedReg.InPrec * (Ts / (2 * SpeedReg.Ti) - SpeedReg.Kp))); 
  } else if (SpeedReg.Out < -SpeedReg.Sat) { 
    SpeedReg.Out = -SpeedReg.Sat; 
    SpeedReg.In = (1 / (SpeedReg.Kp + Ts / (2 * SpeedReg.Ti)) * (SpeedReg.Out - SpeedReg.OutPrec - 
SpeedReg.InPrec * (Ts / (2 * SpeedReg.Ti) - SpeedReg.Kp))); 
  } 
  SpeedReg.OutPrec = SpeedReg.Out; 
  SpeedReg.InPrec = SpeedReg.In; 
 
  //ANELLO DI CORRENTE 
  CurReg.In = (SpeedReg.Out - Current); 
  CurRef = SpeedReg.Out; 
 
  CurReg.Out = (CurReg.In * CurReg.Kp * ((Ts / (2 * CurReg.Ti)) + 1) + CurReg.InPrec * CurReg.Kp * ((Ts / (2 * 
CurReg.Ti)) - 1) + CurReg.OutPrec); 
  if(LimitFT){ 
    CurReg.Out = 0; 
    LimitFT = false; 
  } 
  if (CurReg.Out > CurReg.Sat) { 
    CurReg.Out = CurReg.Sat; 
 
104 
    CurReg.In = (1 / (CurReg.Kp + Ts / (2 * CurReg.Ti)) * (CurReg.Out - CurReg.OutPrec - CurReg.InPrec * (Ts / (2 
* CurReg.Ti) - CurReg.Kp))); 
  } else if (CurReg.Out < -CurReg.Sat) { 
    CurReg.Out = -CurReg.Sat; 
    CurReg.In = (1 / (CurReg.Kp + Ts / (2 * CurReg.Ti)) * (CurReg.Out - CurReg.OutPrec - CurReg.InPrec * (Ts / (2 
* CurReg.Ti) - CurReg.Kp))); 
  } 
  CurReg.OutPrec = CurReg.Out; 
  CurReg.InPrec = CurReg.In; 
 
   
 
  return CurReg.Out; 
} 
 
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
  // SWTRG = 1 Ã¨ necessario per attivare il clock 
  REG_TC0_CCR0 = 5; 
} 
 
// Funzione utilizzata per calcolare il valore della velocitÃ  del motore 
float SpeedCalc(unsigned long dt, int PulseCnt, int CntPrev) { 
  int DeltaCnt = PulseCnt - CntPrev; 
  float DeltaThetaMis = DeltaCnt * RadPerCount; 
 
  float SpeedRad = (DeltaThetaMis / (dt) ) * 1000; 
 
105 
  //SpeedRad = ((TWO_PI * DeltaCnt) / (EncoderQuad * dt) * 1000); 
  return SpeedRad; 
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
 
// Funzione utilizzata per stampare sul monitor e plotter seriale  
void MonitorSeriale(double Setpoint, float Giri, float Error, double Output, int PwmValue, float Current, float AvgCur, 
float SpeedRpm) { 
 
  //Monitor seriale 
  Serial.print("Setpoint:"); 
  Serial.print(Setpoint, 3); 
  Serial.print("\tGiri:"); 
  Serial.print(Giri, 3); 
  Serial.print("\tError:"); 
  Serial.print(Error, 4); 
 
  Serial.print("\tCheckLimit:"); 
  Serial.print(CheckLimit); 
 
106 
 
  Serial.print("\tOutput:"); 
  Serial.print(Output); 
  Serial.print("\tPwmValue:"); 
  Serial.print(PwmValue); 
  // Serial.print("\tCurrent:"); 
  // Serial.print(Current); 
  Serial.print("\tAverage current:"); 
  Serial.print(AvgCur, 4); 
  // Serial.print("\tSpeedRef:"); 
  // Serial.print(SpeedRef, 4); 
  // Serial.print("\tCurrentRef:"); 
  // Serial.print(CurRef, 4); 
  Serial.print("\tSpeed in rpm:"); 
  Serial.println(SpeedRpm, 4); 
} 
#endif 