#include <Wire.h>
#include <Servo.h>

// ============================================================================
// CONFIGURATION DE LA SÉQUENCE THERMOMÈTRE
// ============================================================================
const bool ATTENDRE_BOUTON_START = false; // true = attendre l'appui sur SW3 (broche 34)

// Paramètres de déplacement en crabe (ajustables selon la piste)
// Sens : -1 = Crabe GAUCHE | +1 = Crabe DROITE
const int   SENS_CRABE_1      = -1;   // Premier déplacement en crabe
const float DIST_CRABE_1_CM   = 60.0; // Distance du 1er crabe (en cm)

const int   SENS_CRABE_2      = -1;   // Second déplacement en crabe (remettre -1 ou +1 selon le sens voulu)
const float DIST_CRABE_2_CM   = 60.0; // Distance du 2e crabe (en cm)

// Angles du servomoteur du thermomètre (Curseur sur broche 9)
const int ANGLE_THERMO_LEVE   = 105;
const int ANGLE_THERMO_BAISSE = 15;
const unsigned long DELAI_SERVO_MS_PAR_DEG = 12;

// ============================================================================
// 1. BROCHES MOTEURS, SERVO & BOUTON
// ============================================================================
const byte PWM_FL = 6,  IN1_FL = 4,  IN2_FL = 7;   // M1 : Avant Gauche
const byte PWM_RL = 5,  IN1_RL = 8,  IN2_RL = 12;  // M2 : Arrière Gauche
const byte PWM_RR = 13, IN1_RR = 42, IN2_RR = 44;  // M3 : Arrière Droit
const byte PWM_FR = 11, IN1_FR = 38, IN2_FR = 40;  // M4 : Avant Droit

const byte PIN_SERVO_THERMO = 9; // SERVO2 -> Curseur / Thermomètre
Servo servoThermo;
int angleActuelThermo = ANGLE_THERMO_LEVE;

const byte PIN_BTN_START = 34;

// ============================================================================
// 2. CENTRALE INERTIELLE (LSM6DSOX — Maintien du cap en crabe)
// ============================================================================
uint8_t imuAddr = 0x6A;
bool imuOK = false;
float gyroY_deg_s = 0.0;
float gyroY_bias  = 0.0;
const float SIGNE_GYRO_Y = -1.0;

float Kp_vitY = 2.0;
float Ki_vitY = 20.0;
float Kd_vitY = 0.05;

bool lireGyroY() {
  Wire.beginTransmission(imuAddr);
  Wire.write(0x24);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, (uint8_t)2, (uint8_t)true) != 2) return false;

  int16_t gy = Wire.read() | (Wire.read() << 8);
  gyroY_deg_s = ((float)gy * 0.00875) - gyroY_bias;
  return true;
}

void initIMU() {
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);

  uint8_t adresses[2] = {0x6A, 0x6B};
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(adresses[i]);
    if (Wire.endTransmission(true) == 0) {
      imuAddr = adresses[i];
      Wire.beginTransmission(imuAddr);
      Wire.write(0x12); Wire.write(0x44); Wire.endTransmission(true);
      Wire.beginTransmission(imuAddr);
      Wire.write(0x11); Wire.write(0x40); Wire.endTransmission(true);
      imuOK = true;
      break;
    }
  }

  if (!imuOK) return;

  float somme = 0.0;
  int valides = 0;
  for (int i = 0; i < 400; i++) {
    if (lireGyroY()) {
      somme += gyroY_deg_s;
      valides++;
    }
    delay(2);
  }
  if (valides > 0) gyroY_bias = somme / (float)valides;
}

// ============================================================================
// 3. PILOTAGE MOTEURS, CRABE & SERVOMOTEUR
// ============================================================================
const int PWM_MIN           = 220;
const int VITESSE_BASE      = 255;
const float MS_PAR_CM_CRABE = 24.0;
const unsigned long DUREE_ACCEL = 400;
const unsigned long DUREE_DECEL = 300;

void piloterMoteur(byte pinPWM, byte in1, byte in2, int pwm) {
  int val = constrain(abs(pwm), 0, 255);
  if (pwm > 0)      { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else if (pwm < 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }
  analogWrite(pinPWM, val);
}

void arreterMoteurs() {
  piloterMoteur(PWM_FL, IN1_FL, IN2_FL, 0);
  piloterMoteur(PWM_FR, IN1_FR, IN2_FR, 0);
  piloterMoteur(PWM_RL, IN1_RL, IN2_RL, 0);
  piloterMoteur(PWM_RR, IN1_RR, IN2_RR, 0);
}

void deplacerServoDoucement(int angleCible) {
  while (angleActuelThermo != angleCible) {
    if (angleActuelThermo < angleCible) angleActuelThermo++;
    else angleActuelThermo--;
    servoThermo.write(angleActuelThermo);
    delay(DELAI_SERVO_MS_PAR_DEG);
  }
}

// direction : -1 = Crabe GAUCHE | +1 = Crabe DROITE
void deplacerCrabe(float distance_cm, int direction) {
  if (distance_cm <= 0.1) return;

  int dirFL = direction;
  int dirFR = -direction;
  int dirRL = -direction;
  int dirRR = direction;

  unsigned long dureeMvtMs = (unsigned long)(distance_cm * MS_PAR_CM_CRABE);
  if (dureeMvtMs > (DUREE_ACCEL + DUREE_DECEL)) {
    dureeMvtMs += (DUREE_ACCEL + DUREE_DECEL) / 4;
  }

  float sommeErr = 0.0;
  float precErr  = 0.0;
  unsigned long tDebut = millis();
  unsigned long tPrec  = millis();

  while (millis() - tDebut < dureeMvtMs) {
    unsigned long maintenant = millis();
    if (maintenant - tPrec < 20) continue;
    float dt = (maintenant - tPrec) / 1000.0;
    tPrec = maintenant;

    unsigned long ecoule  = maintenant - tDebut;
    unsigned long restant = dureeMvtMs - ecoule;
    int vBase = VITESSE_BASE;

    if (ecoule < DUREE_ACCEL) {
      vBase = PWM_MIN + (int)((VITESSE_BASE - PWM_MIN) * ((float)ecoule / DUREE_ACCEL));
    } else if (restant < DUREE_DECEL && dureeMvtMs > (DUREE_ACCEL + DUREE_DECEL)) {
      vBase = PWM_MIN + (int)((VITESSE_BASE - PWM_MIN) * ((float)restant / DUREE_DECEL));
    }

    int corrVitY = 0;
    if (imuOK && lireGyroY()) {
      float vitY = (abs(gyroY_deg_s) > 0.06) ? (SIGNE_GYRO_Y * gyroY_deg_s) : 0.0;
      sommeErr = constrain(sommeErr + vitY * dt, -30.0, 30.0);
      float deriv = (vitY - precErr) / dt;
      precErr = vitY;
      corrVitY = constrain((int)((Kp_vitY * vitY) + (Ki_vitY * sommeErr) + (Kd_vitY * deriv)), -50, 50);
    }

    int magFL = constrain(vBase - dirFL * corrVitY, PWM_MIN, 255);
    int magRL = constrain(vBase - dirRL * corrVitY, PWM_MIN, 255);
    int magFR = constrain(vBase + dirFR * corrVitY, PWM_MIN, 255);
    int magRR = constrain(vBase + dirRR * corrVitY, PWM_MIN, 255);

    piloterMoteur(PWM_FL, IN1_FL, IN2_FL, dirFL * magFL);
    piloterMoteur(PWM_RL, IN1_RL, IN2_RL, dirRL * magRL);
    piloterMoteur(PWM_FR, IN1_FR, IN2_FR, dirFR * magFR);
    piloterMoteur(PWM_RR, IN1_RR, IN2_RR, dirRR * magRR);
  }

  arreterMoteurs();
  delay(200);
}

// ============================================================================
// 4. SÉQUENCE MISSION 4 : CRABE -> BAISSER SERVO -> CRABE
// ============================================================================
void executerSequenceThermo() {
  Serial.println("1. Deplacement en crabe...");
  deplacerCrabe(DIST_CRABE_1_CM, SENS_CRABE_1);

  Serial.println("2. Abaissement du servo thermometre...");
  deplacerServoDoucement(ANGLE_THERMO_BAISSE);
  delay(200);

  Serial.println("3. Second deplacement en crabe...");
  deplacerCrabe(DIST_CRABE_2_CM, SENS_CRABE_2);

  Serial.println("Sequence terminee.");
}

// ============================================================================
// 5. SETUP & LOOP
// ============================================================================
bool sequenceFaite = false;

void setup() {
  Serial.begin(9600);

  pinMode(PWM_FL, OUTPUT); pinMode(IN1_FL, OUTPUT); pinMode(IN2_FL, OUTPUT);
  pinMode(PWM_FR, OUTPUT); pinMode(IN1_FR, OUTPUT); pinMode(IN2_FR, OUTPUT);
  pinMode(PWM_RL, OUTPUT); pinMode(IN1_RL, OUTPUT); pinMode(IN2_RL, OUTPUT);
  pinMode(PWM_RR, OUTPUT); pinMode(IN1_RR, OUTPUT); pinMode(IN2_RR, OUTPUT);
  arreterMoteurs();

  pinMode(PIN_BTN_START, INPUT_PULLUP);

  // Initialisation douce du servo en position haute avant attach()
  angleActuelThermo = ANGLE_THERMO_LEVE;
  servoThermo.write(angleActuelThermo);
  servoThermo.attach(PIN_SERVO_THERMO);

  initIMU();

  if (!ATTENDRE_BOUTON_START) {
    delay(2000);
  }
}

void loop() {
  if (!ATTENDRE_BOUTON_START && !sequenceFaite) {
    executerSequenceThermo();
    sequenceFaite = true;
  }

  if (ATTENDRE_BOUTON_START && digitalRead(PIN_BTN_START) == LOW) {
    delay(50);
    if (digitalRead(PIN_BTN_START) == LOW) {
      executerSequenceThermo();
      while (digitalRead(PIN_BTN_START) == LOW) delay(10);
    }
  }

  // Envoyer 'r' dans le Moniteur Série (9600 bauds) relance la séquence
  if (Serial.available() > 0 && Serial.read() == 'r') {
    deplacerServoDoucement(ANGLE_THERMO_LEVE);
    delay(300);
    executerSequenceThermo();
  }
}