// ============================================================================
// TEST PID UNIQUE SUR CAPTEUR ULTRASON 1 (À GAUCHE DU ROBOT) - LIGNE DROITE 10s
// ============================================================================

// --- 1. BROCHES MOTEURS (4 Drivers L298N — sens inversé validé) ---
const byte PWM_FL = 6,  IN1_FL = 4,  IN2_FL = 7;   // M1 : Avant Gauche
const byte PWM_RL = 5,  IN1_RL = 8,  IN2_RL = 12;  // M2 : Arrière Gauche
const byte PWM_RR = 13, IN1_RR = 42, IN2_RR = 44;  // M3 : Arrière Droit
const byte PWM_FR = 11, IN1_FR = 38, IN2_FR = 40;  // M4 : Avant Droit

// --- 2. CAPTEUR ULTRASON 1 (Connecteur J7 : TRIG1 = 30, ECHO1 = 26) ---
const byte PIN_TRIG1 = 30;
const byte PIN_ECHO1 = 26;

// --- 3. RÉGLAGES VITESSE & DURÉE DU TEST ---
const int PWM_MIN                = 145;
const int VITESSE_BASE           = 190;
const unsigned long DUREE_TEST_MS  = 10000; // 10 secondes
const unsigned long DUREE_ACCEL_MS = 400;   // Rampe démarrage doux

// --- 4. RÉGLAGES PID ULTRASON (Mur à GAUCHE) ---
float consigneMur_cm = 4.5; // Calibrée automatiquement au démarrage
float Kp_us = 50;          // Gain proportionnel doux (ne pas mettre 100 !)
float Ki_us = 5;          // Gain intégral léger
float Kd_us = 1.5;          // Gain dérivé (amortit les oscillations)

float distFiltree = -1.0;

// ============================================================================
// FONCTIONS MOTEURS & CAPTEUR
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

float lireUltrason1Cm() {
  digitalWrite(PIN_TRIG1, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG1, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG1, LOW);

  unsigned long duree = pulseIn(PIN_ECHO1, HIGH, 12000); // Timeout 12 ms (~2 m)
  if (duree == 0) return -1.0;
  return (duree * 0.0343) / 2.0;
}

void calibrerDistanceDepart() {
  Serial.println("Calibration du mur gauche en cours...");
  float somme = 0.0;
  int valides = 0;
  for (int i = 0; i < 20; i++) {
    float d = lireUltrason1Cm();
    if (d >= 2.0 && d <= 15.0) {
      somme += d;
      valides++;
    }
    delay(20);
  }
  if (valides >= 5) {
    consigneMur_cm = somme / (float)valides;
    distFiltree = consigneMur_cm;
    Serial.print(">> Calibration OK : Consigne mur gauche = ");
    Serial.print(consigneMur_cm, 1);
    Serial.println(" cm");
  } else {
    consigneMur_cm = 4.5;
    distFiltree = 4.5;
    Serial.println(">> Calibration hors plage : Consigne par defaut = 4.5 cm");
  }
}

// ============================================================================
// LIGNE DROITE DE 10 SECONDES RÉGULÉE PAR PID ULTRASON (MUR À GAUCHE)
// ============================================================================
void lancerLigneDroite10s() {
  Serial.println("==========================================================================");
  Serial.println(">>> DEBUT LIGNE DROITE 10s (Mur a GAUCHE | Serial Monitor 9600 bauds)");
  Serial.println("==========================================================================");

  float sommeErr = 0.0;
  float precErr  = 0.0;

  unsigned long tempsDebut       = millis();
  unsigned long dernierTempsMs   = millis();
  unsigned long dernierAffichage = 0;

  while (millis() - tempsDebut < DUREE_TEST_MS) {
    unsigned long maintenant = millis();

    // Cadence fixe : 25 ms (40 Hz)
    if (maintenant - dernierTempsMs < 25) continue;
    float dt = (maintenant - dernierTempsMs) / 1000.0;
    dernierTempsMs = maintenant;

    // Rampe d'accélération douce au démarrage
    unsigned long ecoule = maintenant - tempsDebut;
    int vitesseCourante = VITESSE_BASE;
    if (ecoule < DUREE_ACCEL_MS) {
      vitesseCourante = PWM_MIN + (int)((VITESSE_BASE - PWM_MIN) * ((float)ecoule / DUREE_ACCEL_MS));
    }

    int corrUS = 0;
    float err = 0.0;
    float dBrute = lireUltrason1Cm();

    // Si le mur gauche est bien détecté entre 2 cm et 20 cm
    
      distFiltree = 0.80 * distFiltree + 0.20 * dBrute;

      // err > 0 : le robot s'éloigne du mur gauche -> corrUS > 0 pour le ramener à GAUCHE
      // err < 0 : le robot est trop près du mur gauche -> corrUS < 0 pour l'écarter à DROITE
      err = distFiltree - consigneMur_cm;

      sommeErr = constrain(sommeErr + err * dt, -120.0, 120.0);
      float deriv = (err - precErr) / dt;
      precErr = err;

      float pid = (Kp_us * err) + (Ki_us * sommeErr) + (Kd_us * deriv);
      corrUS = constrain((int)pid, -150, 150);
   

    // MIXAGE MECANUM CORRIGÉ POUR RAPPEL VERS LA GAUCHE :
    // Quand corrUS > 0 (trop loin du mur gauche), FL et RR augmentent, RL et FR diminuent -> déplace vers la GAUCHE
    int pwmFL = constrain(vitesseCourante + corrUS, PWM_MIN, 255);
    int pwmRL = constrain(vitesseCourante - corrUS, PWM_MIN, 255);
    int pwmFR = constrain(vitesseCourante - corrUS, PWM_MIN, 255);
    int pwmRR = constrain(vitesseCourante + corrUS, PWM_MIN, 255);

    piloterMoteur(PWM_FL, IN1_FL, IN2_FL, pwmFL);
    piloterMoteur(PWM_RL, IN1_RL, IN2_RL, pwmRL);
    piloterMoteur(PWM_FR, IN1_FR, IN2_FR, pwmFR);
    piloterMoteur(PWM_RR, IN1_RR, IN2_RR, pwmRR);

    // Affichage détaillé dans le Serial Monitor toutes les 200 ms
    if (maintenant - dernierAffichage >= 200) {
      dernierAffichage = maintenant;
      Serial.print("t:"); Serial.print(ecoule / 1000.0, 1); Serial.print("s | ");
      Serial.print("Brut:"); Serial.print(dBrute, 1); Serial.print("cm | ");
      Serial.print("Filtre:"); Serial.print(distFiltree, 1); Serial.print("cm | ");
      Serial.print("Err:"); Serial.print(err, 2); Serial.print(" | ");
      Serial.print("PID:"); Serial.print(corrUS); Serial.print(" | ");
      Serial.print("FL:"); Serial.print(pwmFL);
      Serial.print(" RL:"); Serial.print(pwmRL);
      Serial.print(" FR:"); Serial.print(pwmFR);
      Serial.print(" RR:"); Serial.println(pwmRR);
    }
  }

  arreterMoteurs();
  Serial.println("==========================================================================");
  Serial.println("<<< FIN DU TEST 10s (Envoie 'r' dans le Serial Monitor pour relancer)");
  Serial.println("==========================================================================");
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
bool testFait = false;

void setup() {
  Serial.begin(9600);
  while (!Serial && millis() < 1000); // Attente ouverture port série

  pinMode(PWM_FL, OUTPUT); pinMode(IN1_FL, OUTPUT); pinMode(IN2_FL, OUTPUT);
  pinMode(PWM_FR, OUTPUT); pinMode(IN1_FR, OUTPUT); pinMode(IN2_FR, OUTPUT);
  pinMode(PWM_RL, OUTPUT); pinMode(IN1_RL, OUTPUT); pinMode(IN2_RL, OUTPUT);
  pinMode(PWM_RR, OUTPUT); pinMode(IN1_RR, OUTPUT); pinMode(IN2_RR, OUTPUT);
  arreterMoteurs();

  pinMode(PIN_TRIG1, OUTPUT);
  pinMode(PIN_ECHO1, INPUT);

  Serial.println("Initialisation OK. Demarrage dans 2 secondes...");
  delay(2000);
  calibrerDistanceDepart();
}

void loop() {
  if (!testFait) {
    lancerLigneDroite10s();
    testFait = true;
  }

  // Taper 'r' dans le Moniteur Série relance immédiatement un cycle de 10s
  if (Serial.available() > 0 && Serial.read() == 'r') {
    calibrerDistanceDepart();
    lancerLigneDroite10s();
  }
}