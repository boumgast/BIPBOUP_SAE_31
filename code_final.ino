#include <Wire.h>
#include <Servo.h>

// ============================================================================
// CONFIGURATION DES MISSIONS & ANGLES SERVOMOTEURS
// ============================================================================
// Choix au démarrage : 1 = Mission 1 | 2 = Mission 2 | 3 = Mission 3 | 0 = Enchaîner 1 -> 2 -> 3
const int MISSION_AU_DEMARRAGE = 0;
const float DISTANCE_CURSEUR_M3 = 200.0;   // Distance en cm passée à mission_3_curseur() (200 - 100 = 100 cm)
const bool ATTENDRE_BOUTON_START = false;  // Mettre true pour attendre l'appui sur SW3 (broche 34)

// Angles des 2 servomoteurs
const int ANGLE_PORTE_LEVEE     = 100;
const int ANGLE_PORTE_BAISSEE   = 0;
const int ANGLE_CURSEUR_LEVE    = 105;
const int ANGLE_CURSEUR_BAISSE  = 15;
const unsigned long DELAI_SERVO_MS_PAR_DEG = 12;

// ============================================================================
// 1. BROCHES MOTEURS (4 Drivers L298N — sens inversé validé)
// ============================================================================
// M1 : Avant Gauche (FL)
const byte PWM_FL = 6,  IN1_FL = 4,  IN2_FL = 7;
// M2 : Arrière Gauche (RL)
const byte PWM_RL = 5,  IN1_RL = 8,  IN2_RL = 12;
// M3 : Arrière Droit (RR)
const byte PWM_RR = 13, IN1_RR = 42, IN2_RR = 44;
// M4 : Avant Droit (FR)
const byte PWM_FR = 11, IN1_FR = 38, IN2_FR = 40;

// Servomoteurs (Connecteur J2 : *10 = SERVO1, *9 = SERVO2)
const byte PIN_SERVO1_PORTE   = 10; // SERVO1 -> Porte
const byte PIN_SERVO2_CURSEUR = 9;  // SERVO2 -> Curseur
Servo servoPorte;
Servo servoCurseur;

// Bouton Start SW3 (broche 34)
const byte PIN_BTN_START = 34;

// --- États des actionneurs utilisés directement dans les missions ---
bool lever_porte   = false;
bool lever_curseur = false;
bool dernier_etat_porte   = false;
bool dernier_etat_curseur = false;
bool servosInitialises    = false;

int angleActuelPorte   = ANGLE_PORTE_BAISSEE;
int angleActuelCurseur = ANGLE_CURSEUR_BAISSE;

// ============================================================================
// 2. CENTRALE INERTIELLE 6 AXES (Modulino LSM6DSOX vertical : Y haut, X droite, Z avant)
// ============================================================================
uint8_t imuAddr = 0x6A;
bool imuOK = false;

float gyroY_deg_s = 0.0;
float gyroY_bias  = 0.0;

float accelX_g = 0.0, accelY_g = 0.0, accelZ_g = 0.0;
float accelX_bias = 0.0, accelZ_bias = 0.0;

// Vitesse angulaire autour de Y (en deg/s) et consigne fixée à 0.0 deg/s
float vitesseAngY_deg_s = 0.0;
const float CONSIGNE_VITESSE_ANG_Y = 0.0;

// Amortissement anti-glissement instantané (filtre passe-haut sur accelX)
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

  vitesseAngY_deg_s = 0.0;
  Serial.println("Calibration terminee. Consigne vitesse angulaire Y = 0.0 deg/s.");
}

// ============================================================================
// 3. RÉGLAGES VITESSE, ÉCHELLE TEMPS/DISTANCE (EN CM) ET PID VITESSE ANGULAIRE
// ============================================================================
const int PWM_MIN      = 145;
const int VITESSE_BASE = 200;

// Facteurs de conversion centimètres -> durée (20 ms/cm = 2 s pour 1 m)
const float MS_PAR_CM_AVANCE = 20.0; // ms par cm pour avancer() / reculer()
const float MS_PAR_CM_CRABE  = 24.0; // ms par cm pour avancer_gauche() / avancer_droite()

// PID sur la vitesse angulaire Y (Gyroscope Y -> consigne = 0.0 deg/s)
float Kp_vitY = 7;   // Réaction immédiate à la vitesse de rotation (PWM par deg/s)
float Ki_vitY = 18.0;  // Corrige la dérive accumulée si le robot tourne lentement
float Kd_vitY = 0.05;  // Amortissement sur l'accélération angulaire

// Amortissement anti-glissement instantané sur Accel X
float Kd_gliss = 18.0; // Mettre à 0.0 si les vibrations suffisent à perturber

unsigned long dernierTempsIMU = 0;

// ============================================================================
// 4. PILOTAGE MOTEURS & SERVOS
// ============================================================================
void piloterMoteur(byte pinPWM, byte in1, byte in2, int pwm) {
  int val = constrain(abs(pwm), 0, 255);
  if (pwm > 0)      { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); } // Avancer
  else if (pwm < 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  } // Reculer
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  } // Stop
  analogWrite(pinPWM, val);
}

void arreterMoteurs() {
  piloterMoteur(PWM_FL, IN1_FL, IN2_FL, 0);
  piloterMoteur(PWM_FR, IN1_FR, IN2_FR, 0);
  piloterMoteur(PWM_RL, IN1_RL, IN2_RL, 0);
  piloterMoteur(PWM_RR, IN1_RR, IN2_RR, 0);
}

void ecrireAnglesServos() {
  servoPorte.write(angleActuelPorte);
  servoCurseur.write(angleActuelCurseur);
}

void mettreAJourCapIMU() {
  unsigned long maintenant = millis();
  if (maintenant - dernierTempsIMU < 20) return;
  dernierTempsIMU = maintenant;

  if (!imuOK || !lireIMU6Axes()) return;

  if (abs(gyroY_deg_s) < 0.05 && abs(accelX_g) < 0.02 && abs(accelZ_g) < 0.02) {
    gyroY_bias += gyroY_deg_s * 0.02;
  }

  vitesseAngY_deg_s = (abs(gyroY_deg_s) > 0.06) ? (SIGNE_GYRO_Y * gyroY_deg_s) : 0.0;
}

void synchroniserServos() {
  int ciblePorte   = lever_porte   ? ANGLE_PORTE_LEVEE   : ANGLE_PORTE_BAISSEE;
  int cibleCurseur = lever_curseur ? ANGLE_CURSEUR_LEVE  : ANGLE_CURSEUR_BAISSE;

  if (!servosInitialises) {
    angleActuelPorte   = ciblePorte;
    angleActuelCurseur = cibleCurseur;
    ecrireAnglesServos();
    servosInitialises    = true;
    dernier_etat_porte   = lever_porte;
    dernier_etat_curseur = lever_curseur;
    delay(250);
    return;
  }

  dernier_etat_porte   = lever_porte;
  dernier_etat_curseur = lever_curseur;

  while (angleActuelPorte != ciblePorte || angleActuelCurseur != cibleCurseur) {
    if (angleActuelPorte < ciblePorte)      angleActuelPorte++;
    else if (angleActuelPorte > ciblePorte) angleActuelPorte--;

    if (angleActuelCurseur < cibleCurseur)      angleActuelCurseur++;
    else if (angleActuelCurseur > cibleCurseur) angleActuelCurseur--;

    ecrireAnglesServos();

    unsigned long tPas = millis();
    while (millis() - tPas < DELAI_SERVO_MS_PAR_DEG) {
      mettreAJourCapIMU();
    }
  }
}

// Attente active entre missions (maintient l'IMU et les servos à jour pendant dureeMs)
void pauseEntreMissions(unsigned long dureeMs) {
  Serial.println("--- Pause de 2 secondes avant la mission suivante ---");
  unsigned long t0 = millis();
  while (millis() - t0 < dureeMs) {
    mettreAJourCapIMU();
    ecrireAnglesServos();
  }
}

// ============================================================================
// 5. DÉPLACEMENTS MECANUM RÉGULÉS EN VITESSE ANGULAIRE Y (DISTANCES EN CM)
// ============================================================================
void executerMouvementRegule(float distance_cm, int dirFL, int dirFR, int dirRL, int dirRR) {
  synchroniserServos();

  if (distance_cm <= 0.1) return;

  bool estCrabe = (dirFL != dirRL);
  float msParCm = estCrabe ? MS_PAR_CM_CRABE : MS_PAR_CM_AVANCE;
  unsigned long dureeMvtMs = (unsigned long)(distance_cm * msParCm);

  float sommeErrVitY = 0.0;
  float precErrVitY  = 0.0;
  accelX_filtre = 0.0;

  unsigned long tempsDebutMvt    = millis();
  unsigned long dernierTempsMs   = millis();
  unsigned long dernierAffichage = 0;

  while (millis() - tempsDebutMvt < dureeMvtMs) {
    unsigned long maintenant = millis();

    // Cadence fixe : 20 ms (50 Hz)
    if (maintenant - dernierTempsMs < 20) continue;
    float dt = (maintenant - dernierTempsMs) / 1000.0;
    dernierTempsMs  = maintenant;
    dernierTempsIMU = maintenant;

    int corrVitY  = 0;
    int corrGliss = 0;

    if (imuOK && lireIMU6Axes()) {
      // A. VITESSE ANGULAIRE AUTOUR DE Y : Lecture directe Gyroscope Y + PID (consigne = 0.0 deg/s)
      if (abs(gyroY_deg_s) < 0.05 && abs(accelX_g) < 0.02 && abs(accelZ_g) < 0.02) {
        gyroY_bias += gyroY_deg_s * 0.02;
      }

      vitesseAngY_deg_s = (abs(gyroY_deg_s) > 0.06) ? (SIGNE_GYRO_Y * gyroY_deg_s) : 0.0;

      float errVitY   = vitesseAngY_deg_s - CONSIGNE_VITESSE_ANG_Y;
      sommeErrVitY    = constrain(sommeErrVitY + errVitY * dt, -30.0, 30.0);
      float derivVitY = (errVitY - precErrVitY) / dt;
      precErrVitY     = errVitY;

      float pidVitY = (Kp_vitY * errVitY) + (Ki_vitY * sommeErrVitY) + (Kd_vitY * derivVitY);
      corrVitY = constrain((int)pidVitY, -55, 55);

      // B. AMORTISSEMENT ANTI-GLISSEMENT : Filtre passe-haut sur Accel X (en avance/recul)
      if (!estCrabe) {
        float accelX_ms2 = SIGNE_ACCEL_X * accelX_g * 9.81;
        accelX_filtre = 0.75 * accelX_filtre + 0.25 * accelX_ms2;

        if (abs(accelX_filtre) > 0.35) {
          corrGliss = constrain((int)(Kd_gliss * accelX_filtre), -20, 20);
        } else {
          corrGliss = 0;
        }
      }
    }

    // C. MIXAGE MECANUM VALIDÉ (Avant, Arrière et Crabe)
    int magFL = constrain(VITESSE_BASE - dirFL * corrVitY - corrGliss, PWM_MIN, 255);
    int magRL = constrain(VITESSE_BASE - dirRL * corrVitY + corrGliss, PWM_MIN, 255);
    int magFR = constrain(VITESSE_BASE + dirFR * corrVitY + corrGliss, PWM_MIN, 255);
    int magRR = constrain(VITESSE_BASE + dirRR * corrVitY - corrGliss, PWM_MIN, 255);

    int pwmFL = dirFL * magFL;
    int pwmRL = dirRL * magRL;
    int pwmFR = dirFR * magFR;
    int pwmRR = dirRR * magRR;

    piloterMoteur(PWM_FL, IN1_FL, IN2_FL, pwmFL);
    piloterMoteur(PWM_RL, IN1_RL, IN2_RL, pwmRL);
    piloterMoteur(PWM_FR, IN1_FR, IN2_FR, pwmFR);
    piloterMoteur(PWM_RR, IN1_RR, IN2_RR, pwmRR);
    ecrireAnglesServos();

    // Affichage Moniteur Série toutes les 250 ms
    if (maintenant - dernierAffichage >= 250) {
      dernierAffichage = maintenant;
      Serial.print("VitY:"); Serial.print(vitesseAngY_deg_s, 1);
      Serial.print("deg/s | AccX:"); Serial.print(accelX_filtre, 2);
      Serial.print(" | FL:"); Serial.print(pwmFL);
      Serial.print(" RL:"); Serial.print(pwmRL);
      Serial.print(" FR:"); Serial.print(pwmFR);
      Serial.print(" RR:"); Serial.println(pwmRR);
    }
  }

  arreterMoteurs();
  delay(150); // Stabilisation entre deux segments
}

// --- Les 4 fonctions de déplacement (distances en cm) ---
void avancer(float distance_cm) {
  if (distance_cm < 0) { executerMouvementRegule(-distance_cm, -1, -1, -1, -1); return; }
  executerMouvementRegule(distance_cm, +1, +1, +1, +1);
}

void reculer(float distance_cm) {
  if (distance_cm < 0) { executerMouvementRegule(-distance_cm, +1, +1, +1, +1); return; }
  executerMouvementRegule(distance_cm, -1, -1, -1, -1);
}

void avancer_gauche(float distance_cm) {
  if (distance_cm < 0) { executerMouvementRegule(-distance_cm, +1, -1, -1, +1); return; }
  executerMouvementRegule(distance_cm, -1, +1, +1, -1);
}

void avancer_droite(float distance_cm) {
  if (distance_cm < 0) { executerMouvementRegule(-distance_cm, -1, +1, +1, -1); return; }
  executerMouvementRegule(distance_cm, +1, -1, -1, +1);
}

// ============================================================================
// 6. MISSIONS
// ============================================================================
String mission_1_kapla_grenier() {
  Serial.println(">>> Debut Mission 1 : Kapla Grenier");
  lever_porte = true;
  lever_curseur = true;

  avancer(130);
  lever_porte = false;
  reculer(130);
  lever_porte = true;

  synchroniserServos();
  Serial.println("<<< Mission 1 : finis");
  return "finis";
}

String mission_2_kapla_garde_manger() {
  Serial.println(">>> Debut Mission 2 : Kapla Garde-Manger");
  lever_porte = true;
  lever_curseur = true;

  avancer(220);
  lever_porte = false;
  reculer(100);
  lever_porte = true;

  synchroniserServos();
  Serial.println("<<< Mission 2 : finis");
  return "finis";
}

String mission_3_curseur(float distance_cm) {
  Serial.println(">>> Debut Mission 3 : Curseur");
  lever_porte = true;
  lever_curseur = true;

  reculer(140);

  synchroniserServos();
  Serial.println("<<< Mission 3 : finis");
  return "finis";
}

// ============================================================================
// 7. SETUP & LOOP PRINCIPALE
// ============================================================================
bool missionsTerminees = false;

void lancerSelectionMission(int choix) {
  if (choix == 1) {
    mission_1_kapla_grenier();
  } else if (choix == 2) {
    mission_2_kapla_garde_manger();
  } else if (choix == 3) {
    mission_3_curseur(DISTANCE_CURSEUR_M3);
  } else {
    mission_1_kapla_grenier();
    pauseEntreMissions(2000);
    mission_2_kapla_garde_manger();
    pauseEntreMissions(2000);
    mission_3_curseur(DISTANCE_CURSEUR_M3);
  }
}

void setup() {
  Serial.begin(9600);

  pinMode(PWM_FL, OUTPUT); pinMode(IN1_FL, OUTPUT); pinMode(IN2_FL, OUTPUT);
  pinMode(PWM_FR, OUTPUT); pinMode(IN1_FR, OUTPUT); pinMode(IN2_FR, OUTPUT);
  pinMode(PWM_RL, OUTPUT); pinMode(IN1_RL, OUTPUT); pinMode(IN2_RL, OUTPUT);
  pinMode(PWM_RR, OUTPUT); pinMode(IN1_RR, OUTPUT); pinMode(IN2_RR, OUTPUT);
  arreterMoteurs();

  pinMode(PIN_BTN_START, INPUT_PULLUP);

  // Servomoteurs branchés selon le schéma : SERVO1 (pin 10) = Porte, SERVO2 (pin 9) = Curseur
  servoPorte.attach(PIN_SERVO1_PORTE);
  servoCurseur.attach(PIN_SERVO2_CURSEUR);
  ecrireAnglesServos();

  initIMU();

  dernierTempsIMU = millis();

  if (ATTENDRE_BOUTON_START) {
    Serial.println("Pret ! Appuie sur le bouton START (broche 34) ou envoie '1', '2', '3' sur le port Serie...");
  } else {
    Serial.println("Demarrage automatique dans 2.0 s (Consigne = 0.0 deg/s)...");
    delay(2000);
    vitesseAngY_deg_s = 0.0;
    dernierTempsIMU = millis();
  }
}

void loop() {
  // Lancement automatique une seule fois (si ATTENDRE_BOUTON_START == false)
  if (!ATTENDRE_BOUTON_START && !missionsTerminees) {
    lancerSelectionMission(MISSION_AU_DEMARRAGE);
    missionsTerminees = true;
    Serial.println("=== TOUTES LES MISSIONS SONT TERMINEES ===");
  }

  // Lancement par le bouton physique SW3 (broche 34, actif à LOW)
  if (ATTENDRE_BOUTON_START && digitalRead(PIN_BTN_START) == LOW) {
    delay(50);
    if (digitalRead(PIN_BTN_START) == LOW) {
      vitesseAngY_deg_s = 0.0;
      lancerSelectionMission(MISSION_AU_DEMARRAGE);
      while (digitalRead(PIN_BTN_START) == LOW) delay(10);
    }
  }

  // Possibilité de relancer une mission à la demande depuis le Moniteur Série ('1', '2', '3', '0')
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '1') lancerSelectionMission(1);
    else if (c == '2') lancerSelectionMission(2);
    else if (c == '3') lancerSelectionMission(3);
    else if (c == '0') lancerSelectionMission(0);
  }

  // Maintien des servos et du suivi vitesse angulaire IMU au repos
  mettreAJourCapIMU();
  ecrireAnglesServos();
}