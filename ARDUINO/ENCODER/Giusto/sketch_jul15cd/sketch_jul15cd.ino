#include <Encoder.h>
#define GearRed 152
#define EncoderPpr 1024                 // Pulse per revolution dell'encoder
#define MotorPpr (EncoderPpr * GearRed) // Pulse per revolution a valle del riduttore
#define EncoderQuad (MotorPpr * 4)      // L'encoder in quadratura conta 4 fronti per ogni pulse

// Pin definitions
const int encoderPinA = 2;  // Encoder pin A
const int encoderPinB = 13; // Encoder pin B

const int debugPin = 52; // Pin di debug, scegli un pin disponibile

// Encoder object
Encoder encoder(encoderPinA, encoderPinB);

unsigned long t4, t3, t2, t1;
unsigned long dt = 0;

const int debugPin = 52; // Pin di debug, scegli un pin disponibile

// Definisci il pin PWM
int pwmPin = 3;

// Frequenza desiderata in Hz
int frequency = 28000;

// Calcola il periodo in microsecondi
int period = 1000000 / frequency;

#define EncPinA 2
#define EncPinB 13

//Utilizzo di maschere per i pin dell'encoder
const unsigned int mask_EncPinA = digitalPinToBitMask(EncPinA);
const unsigned int mask_EncPinB = digitalPinToBitMask(EncPinB);

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(debugPin, OUTPUT); // Configura il pin di debug come output
  pinMode(pwmPin,OUTPUT);
  adc_setup();
  pwm_setup();

   // Inizializzazione dei pin per la lettura dell'encoder
  REG_PIOB_PDR = mask_EncPinA;    // Attivate peripheral function (disabilitate le funzioni di PIO)
  REG_PIOB_ABSR |= mask_EncPinA;  // Scelta peripheral option B
  REG_PIOB_PDR = mask_EncPinB;    // Attivate peripheral function (disabilitate le funzioni di PIO)
  REG_PIOB_ABSR |= mask_EncPinB;  // Scelta peripheral option B

  // Attivazione del clock per TC0
  activateCNT_TC0();
}

void loop() {
  // Loop vuoto poiché tutto è gestito dagli interrupt
  // Duty cycle desiderato in percentuale
  int d = 1;
  int dutyCycle=100;//map(d,0,256,0,100);
  // Calcola il tempo di accensione in microsecondi
  double onTime = (period * dutyCycle) / 100;

  // Calcola il tempo di spegnimento in microsecondi
  double offTime = period - onTime;
  // Genera il segnale PWM
  digitalWrite(pwmPin, HIGH);
  //NVIC_EnableIRQ(ADC_IRQn);
  
  delayMicroseconds(onTime/2);
  ADC_Handler();lo
  delayMicroseconds(onTime/2);
  digitalWrite(pwmPin, LOW);
  delayMicroseconds(offTime);

  double position = encoder.read();
  double posizione=position/EncoderQuad;
  //Serial.print("Position: ");
  //Serial.println(posizione);
  
  // Calculate speed (example calculation, adjust as needed)
  static long lastPosition = 0;
  static unsigned long lastTime = 0;
  
  unsigned long currentTime = micros();
  long deltaPosition = position - lastPosition;
  unsigned long deltaTime = currentTime - lastTime;
  
  float speed = (deltaPosition / (float)deltaTime) * 100; // Speed in counts per second
  float speedRpm=((TWO_PI*speed)/(EncoderQuad*deltaTime)*1000);
  //Serial.print("Speed: ");
  //Serial.println(speed,6);
  
  // Update last position and time
  lastPosition = position;
  lastTime = currentTime;
  

  //VarReading();
  
}

/*************  Configure ADC function  *******************/
void adc_setup() {
  PMC->PMC_PCER1 |= PMC_PCER1_PID37;                    // Abilita l'alimentazione dell'ADC

  ADC->ADC_CR = ADC_CR_SWRST;                           // Resetta l'ADC
  ADC->ADC_MR =  ADC_MR_TRGEN_EN                        // Abilita il trigger hardware
                  | ADC_MR_TRGSEL_ADC_TRIG5             // Seleziona il trigger PWM Event Line 1
                  | ADC_MR_PRESCAL(1);                  // Prescaler
  
  ADC->ADC_IER = ADC_IER_EOC7;                          // Abilita l'interrupt End Of Conversion per il canale 7
  //NVIC_EnableIRQ(ADC_IRQn);                             // Abilita l'interrupt ADC nel NVIC
  ADC->ADC_CHER = ADC_CHER_CH7;                         // Abilita il canale 7 (A0)
}

void ADC_Handler() {
  static uint32_t Count;
  volatile uint32_t result = ADC->ADC_CDR[7];  // Legge e pulisce il registro di stato

  // Setta il pin di debug alto all'inizio dell'handler
  digitalWrite(debugPin, HIGH);

  // Solo per debugging
  if (Count++ > 20000) {  // Per 20 kHz
    Count = 0;
    PIOB->PIO_ODSR ^= PIO_ODSR_P27;    // Inverti lo stato del LED ogni 1 Hz
  }

  // Setta il pin di debug basso alla fine dell'handler
  digitalWrite(debugPin, LOW);
}

/*************  Configure PWM Event Line 1  ************/
void pwm_setup() {
  PMC->PMC_PCER1 |= PMC_PCER1_PID36;                             // Abilita l'alimentazione del controller PWM

  // Configura il canale di riferimento PWM 0: Clock/Frequenza/Allineamento
  PWM->PWM_CLK = PWM_CLK_PREB(0b0000) | PWM_CLK_DIVB(1);         // Imposta il clock PWM a MCK = 84 MHz
  PWM->PWM_CH_NUM[0].PWM_CMR = PWM_CMR_CPRE_CLKB;                // Periodo allineato a sinistra, sorgente clock CLKB su canale 0
  PWM->PWM_CH_NUM[0].PWM_CPRD = 4200;                            // Imposta la frequenza PWM per triggerare l'ADC: Mck/CPRD/DIVB/PREB = F ;

  PWM->PWM_CMP[0].PWM_CMPV = PWM_CMPV_CV(200);                   // Definisce il valore di confronto nel canale 0
                                                                 // Qualsiasi valore tra 1 e PWM_CPRD
  PWM->PWM_CMP[0].PWM_CMPM = PWM_CMPM_CEN;                       // Abilita il confronto

  PWM->PWM_ELMR[1] = PWM_ELMR_CSEL0;                             // Trigger Event Line 1 secondo CMPV del canale 0

  PWM->PWM_ENA = PWM_ENA_CHID0;                                  // Avvia il PWM sul canale 0
}

/*VarReading(){
  PulseCnt = REG_TC0_CV0;                // Lettura dei ppr dell'encoder
  Giri = (float)PulseCnt / EncoderQuad;  // Conversione da ppr a giri del motore (a valle del riduttore)
  // Lettura velocità
  SpeedRad = SpeedCalc(dt, PulseCnt, CntPrev);
  SpeedRpm = SpeedRad * RadToRpm;
  CntPrev = PulseCnt;

}*/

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
  
  //sintesi:
  //Abilita il clock per il TC0.
/*Configura il TC0 per operare in modalità capture, utilizzando il fronte di salita del pin A6 come trigger.
Configura il TC0 per misurare la posizione di un encoder in quadratura senza filtri.
Attiva il clock del TC0 e resetta il contatore per iniziare la misura.*/
}
