#include <Encoder.h>

#define GearRed 152
#define EncoderPpr 1024                 // Pulse per revolution dell'encoder
#define MotorPpr (EncoderPpr * GearRed) // Pulse per revolution a valle del riduttore
#define EncoderQuad (MotorPpr * 4)      // L'encoder in quadratura conta 4 fronti per ogni pulse

// Pin definitions
const int encoderPinA = 2;  // Encoder pin A
const int encoderPinB = 13; // Encoder pin B

// Encoder object
Encoder encoder(encoderPinA, encoderPinB);

unsigned long t4, t3, t2, t1;
unsigned long dt = 0;

int pwmPin = 3;

void setup() {
  Serial.begin(115200);
  pinMode(pwmPin,OUTPUT);
}

void loop() {

  // Frequenza desiderata in Hz
  int frequency = 480000;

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


  dt=micros()-t1;
  // Read encoder position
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
  
  //delay(100); // Adjust delay as needed
}
