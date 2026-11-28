// Definisci il pin PWM
int pwmPin = 3;

unsigned long dt, t1;

void setup() {
  // Imposta il pin come output
  pinMode(pwmPin, OUTPUT);
  // Duty cycle desiderato in percentuale
}

void loop() {
  // Frequenza desiderata in Hz
  int frequency = 20000;

  // Calcola il periodo in microsecondi
  int period = 1000000 / frequency;

  int d = 260;
  int dutyCycle = map(d, 0, 256, 0, 100);
  // Calcola il tempo di accensione in microsecondi
  int onTime = (period * dutyCycle) / 100;

  // Calcola il tempo di spegnimento in microsecondi
  int offTime = period - onTime;

  //dt = micros() - t1;

  // Genera il segnale PWM
  digitalWrite(pwmPin, HIGH);
  delayMicroseconds(onTime);
  digitalWrite(pwmPin, LOW);
  delayMicroseconds(offTime);
}
