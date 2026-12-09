#include <Wire.h>

// ============================================================================
// 1. BROCHES MOTEURS (4 Drivers L298N — sens inversé pour avancer)
// ============================================================================
// M1 : Avant Gauche (FL)
const byte PWM_FL = 6,  IN1_FL = 4,  IN2_FL = 7;
// M2 : Arrière Gauche (RL)
const byte PWM_RL = 5,  IN1_RL = 8,  IN2_RL = 12;
// M3 : Arrière Droit (RR)
const byte PWM_RR = 13, IN1_RR = 42, IN2_RR = 44;
// M4 : Avant Droit (FR)
const byte PWM_FR = 11, IN1_FR = 38, IN2_FR = 40;

// ============================================================================
// 2. CENTRALE INERTIELLE 6 AXES (Modulino LSM6DSOX vertical : Y haut, X droite, Z avant)
// ============================================================================
uint8_t imuAddr = 0x6A;
bool imuOK = false;

float gyroY_deg_s = 0.0;
float gyroY_bias  = 0.0;

float accelX_g = 0.0, accelY_g = 0.0, accelZ_g = 0.0;
float accelX_bias = 0.0, accelZ_bias = 0.0;

// Angle Y initialisé à 0.0° et consigne fixée à 0.0°
float angleY_deg = 0.0;
const float CONSIGNE_ANGLE_Y = 0.0;

// Amortissement anti-glissement instantané (filtre passe-haut sur accelX, sans double intégration)
float accelX_filtre = 0.0;

const float SIGNE_GYRO_Y  = -1.0;
const float SIGNE_ACCEL_X =  1.0;

bool lireIMU6Axes() {
  Wire.beginTransmission(imuAddr);
  Wire.write(0x22); // Lecture groupée : Gyro (X,Y,Z) + Accel (X,Y,Z) = 12 octets
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddr, (uint8_t)12, (uint8_t)true) != 12) return false;

  int16_t gx = Wire.read() | (Wire.read() << 8);
  int16_t gy = Wire.read() | (Wire.read() << 8);
  int16_t gz = Wire.read() | (Wire.read() << 8);
  int16_t ax = Wire.read() | (Wire.read() << 8);
  int16_t ay = Wire.read() | (Wire.read() << 8);
  int16_t az = Wire.read() | (Wire.read() << 8);
  (void)gx; (void)gz;

  // Gyroscope Y vertical (8.75 mdps/LSB à ±250 dps)
  gyroY_deg_s = ((float)gy * 0.00875) - gyroY_bias;

  // Accéléromètres (0.061 mg/LSB à ±2g)
  accelX_g = ((float)ax * 0.000061) - accelX_bias;
  accelY_g =  (float)ay * 0.000061;
  accelZ_g = ((float)az * 0.000061) - accelZ_bias;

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
      Wire.write(0x12); Wire.write(0x44); Wire.endTransmission(true); // BDU activé
      Wire.beginTransmission(imuAddr);
      Wire.write(0x10); Wire.write(0x40); Wire.endTransmission(true); // Accel 104 Hz (±2g)
      Wire.beginTransmission(imuAddr);
      Wire.write(0x11); Wire.write(0x40); Wire.endTransmission(true); // Gyro 104 Hz (±250 dps)
      imuOK = true;
      Serial.print("IMU 6 axes detecte sur 0x"); Serial.println(imuAddr, HEX);
      break;
    }
  }

  if (!imuOK) {
    Serial.println("ERREUR : IMU non detecte !");
    return;
  }

  // Calibration longue à l'arrêt (1.0 s -> 500 échantillons) pour un biais ultra-précis
  gyroY_bias  = 0.0;
  accelX_bias = 0.0;
  accelZ_bias = 0.0;
  float sommeGY = 0.0, sommeAX = 0.0, sommeAZ = 0.0;
  int valides = 0;

  for (int i = 0; i < 500; i++) {
    if (lireIMU6Axes()) {
      sommeGY += gyroY_deg_s;
      sommeAX += accelX_g;
      sommeAZ += accelZ_g;
      valides++;
    }
    delay(2);
  }

  if (valides > 0) {
    gyroY_bias  = sommeGY / (float)valides;
    accelX_bias = sommeAX / (float)valides;
    accelZ_bias = sommeAZ / (float)valides;
  }

  angleY_deg = 0.0;
  Serial.println("Calibration terminee. Angle Y initialise a 0.0 deg.");
}

// ============================================================================
// 3. RÉGLAGES VITESSE, TEMPS ET PID (CONSIGNE = 0.0°)
// ============================================================================
const int PWM_MIN      = 145;
const int VITESSE_BASE = 200;

// PID de cap (Gyroscope Y -> consigne = 0.0°)
float Kp_cap = 24.0;
float Ki_cap = 10.0;
float Kd_cap = 1.0;

// Amortissement anti-glissement instantané sur Accel X (sans dérive cumulative)
float Kd_gliss = 18.0; // Mettre à 0.0 si les vibrations suffisent à perturber

const unsigned long DUREE_RECUL_MS = 10000;

float sommeErrAngle = 0.0;
float precErrAngle  = 0.0;
unsigned long tempsDebutMvt  = 0;
unsigned long dernierTempsMs = 0;
bool enMouvement = false;

// ============================================================================
// 4. PILOTAGE MOTEURS
// ============================================================================
void piloterMoteur(byte pinPWM, byte in1, byte in2, int pwm) {
  int val = constrain(abs(pwm), 0, 255);
  if (pwm > 0)      { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); } // Avancer
  else if (pwm < 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  } // Reculer
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  } // Stop
  analogWrite(pinPWM, val);
}

void arreterTout() {
  piloterMoteur(PWM_FL, IN1_FL, IN2_FL, 0);
  piloterMoteur(PWM_FR, IN1_FR, IN2_FR, 0);
  piloterMoteur(PWM_RL, IN1_RL, IN2_RL, 0);
  piloterMoteur(PWM_RR, IN1_RR, IN2_RR, 0);
}

// ============================================================================
// 5. SETUP & LOOP (Cadence fixe 20 ms / 50 Hz — MARCHE ARRIÈRE)
// ============================================================================
void setup() {
  Serial.begin(9600);

  pinMode(PWM_FL, OUTPUT); pinMode(IN1_FL, OUTPUT); pinMode(IN2_FL, OUTPUT);
  pinMode(PWM_FR, OUTPUT); pinMode(IN1_FR, OUTPUT); pinMode(IN2_FR, OUTPUT);
  pinMode(PWM_RL, OUTPUT); pinMode(IN1_RL, OUTPUT); pinMode(IN2_RL, OUTPUT);
  pinMode(PWM_RR, OUTPUT); pinMode(IN1_RR, OUTPUT); pinMode(IN2_RR, OUTPUT);
  arreterTout();

  initIMU();

  Serial.println("Demarrage en marche arriere dans 2 secondes (Consigne = 0.0 deg)...");
  delay(2000);

  angleY_deg     = 0.0;
  sommeErrAngle  = 0.0;
  precErrAngle   = 0.0;
  accelX_filtre  = 0.0;
  tempsDebutMvt  = millis();
  dernierTempsMs = millis();
  enMouvement    = true;
}

void loop() {
  if (!enMouvement) return;

  unsigned long maintenant = millis();

  if (maintenant - tempsDebutMvt >= DUREE_RECUL_MS) {
    arreterTout();
    enMouvement = false;
    Serial.println("Fin du mouvement.");
    return;
  }

  // Cadence fixe : 20 ms (50 Hz)
  if (maintenant - dernierTempsMs < 20) return;
  float dt = (maintenant - dernierTempsMs) / 1000.0;
  dernierTempsMs = maintenant;

  int corrCap   = 0;
  int corrGliss = 0;

  if (imuOK && lireIMU6Axes()) {
    // ------------------------------------------------------------------------
    // A. ANGLE AUTOUR DE Y : Intégration Gyroscope Y propre
    //    (Le repère de l'IMU ne change pas sur le châssis, le signe est inversé au mixage)
    // ------------------------------------------------------------------------
    if (abs(gyroY_deg_s) < 0.05 && abs(accelX_g) < 0.02 && abs(accelZ_g) < 0.02) {
      gyroY_bias += gyroY_deg_s * 0.02;
    }

    float gyroRate = (abs(gyroY_deg_s) > 0.06) ? (SIGNE_GYRO_Y * gyroY_deg_s) : 0.0;
    angleY_deg += gyroRate * dt;

    // PID sur l'angle Y par rapport à la consigne 0.0°
    float errAngle   = angleY_deg - CONSIGNE_ANGLE_Y;
    sommeErrAngle    = constrain(sommeErrAngle + errAngle * dt, -25.0, 25.0);
    float derivAngle = (errAngle - precErrAngle) / dt;
    precErrAngle     = errAngle;

    float pidCap = (Kp_cap * errAngle) + (Ki_cap * sommeErrAngle) + (Kd_cap * derivAngle);
    corrCap = constrain((int)pidCap, -55, 55);

    // ------------------------------------------------------------------------
    // B. AMORTISSEMENT ANTI-GLISSEMENT : Filtre passe-haut sur Accel X
    // ------------------------------------------------------------------------
    float accelX_ms2 = SIGNE_ACCEL_X * accelX_g * 9.81;
    accelX_filtre = 0.75 * accelX_filtre + 0.25 * accelX_ms2;

    if (abs(accelX_filtre) > 0.35) {
      corrGliss = constrain((int)(Kd_gliss * accelX_filtre), -20, 20);
    } else {
      corrGliss = 0;
    }
  }

  // --------------------------------------------------------------------------
  // C. MIXAGE MECANUM INVERSÉ POUR LA MARCHE ARRIÈRE
  //    - VITESSE_BASE négative (-200)
  //    - Signes inversés sur corrCap (+ à gauche, - à droite) et corrGliss
  //      pour compenser le mouvement vers l'arrière dans le repère de l'IMU
  // --------------------------------------------------------------------------
  int pwmFL = constrain(-VITESSE_BASE - corrCap - corrGliss, -255, -PWM_MIN);
  int pwmRL = constrain(-VITESSE_BASE - corrCap + corrGliss, -255, -PWM_MIN);
  int pwmFR = constrain(-VITESSE_BASE + corrCap + corrGliss, -255, -PWM_MIN);
  int pwmRR = constrain(-VITESSE_BASE + corrCap - corrGliss, -255, -PWM_MIN);

  piloterMoteur(PWM_FL, IN1_FL, IN2_FL, pwmFL);
  piloterMoteur(PWM_RL, IN1_RL, IN2_RL, pwmRL);
  piloterMoteur(PWM_FR, IN1_FR, IN2_FR, pwmFR);
  piloterMoteur(PWM_RR, IN1_RR, IN2_RR, pwmRR);

  // Affichage Moniteur Série toutes les 250 ms
  static unsigned long dernierAffichage = 0;
  if (maintenant - dernierAffichage >= 250) {
    dernierAffichage = maintenant;
    Serial.print("RECUL | AngY:"); Serial.print(angleY_deg, 1);
    Serial.print("deg | AccX:"); Serial.print(accelX_filtre, 2);
    Serial.print(" | FL:"); Serial.print(pwmFL);
    Serial.print(" RL:"); Serial.print(pwmRL);
    Serial.print(" FR:"); Serial.print(pwmFR);
    Serial.print(" RR:"); Serial.println(pwmRR);
  }
}