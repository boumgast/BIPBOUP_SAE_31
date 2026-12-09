// ============================================================================
// BROCHES MOTEURS (4 Drivers L298N - Puissance 100% - Drivers 3 et 4 inversés)
// ============================================================================

// Moteur 1 : Avant Gauche (Driver 1)
const byte ENA_1 = 6;
const byte IN1_1 = 4;
const byte IN2_1 = 7;

// Moteur 2 : Arrière Gauche (Driver 2)
const byte ENA_2 = 5;
const byte IN1_2 = 8;
const byte IN2_2 = 12;

// Moteur 3 : Arrière Droit (Driver 3) -> Pin 13
const byte ENA_3 = 13;
const byte IN1_3 = 42;
const byte IN2_3 = 44;

// Moteur 4 : Avant Droit (Driver 4) -> Pin 11
const byte ENA_4 = 11;
const byte IN1_4 = 38;
const byte IN2_4 = 40;

const int VITESSE_MAX = 255; // 100% de puissance

void setup() {
  pinMode(ENA_1, OUTPUT); pinMode(IN1_1, OUTPUT); pinMode(IN2_1, OUTPUT);
  pinMode(ENA_2, OUTPUT); pinMode(IN1_2, OUTPUT); pinMode(IN2_2, OUTPUT);
  pinMode(ENA_3, OUTPUT); pinMode(IN1_3, OUTPUT); pinMode(IN2_3, OUTPUT);
  pinMode(ENA_4, OUTPUT); pinMode(IN1_4, OUTPUT); pinMode(IN2_4, OUTPUT);

  // Moteurs à l'arrêt au démarrage
  analogWrite(ENA_1, 0);
  analogWrite(ENA_2, 0);
  analogWrite(ENA_3, 0);
  analogWrite(ENA_4, 0);

  // Petite pause de 2 secondes au démarrage (mets 0 pour un démarrage immédiat)
  delay(2000);

  // Sens de rotation : tous les moteurs en marche avant
  // (Inverse HIGH et LOW sur le moteur concerné s'il tourne à l'envers)
  digitalWrite(IN1_1, HIGH); digitalWrite(IN2_1, LOW); // M1 (Driver 1 - Pin 6)
  digitalWrite(IN1_2, HIGH); digitalWrite(IN2_2, LOW); // M2 (Driver 2 - Pin 5)
  digitalWrite(IN1_3, HIGH); digitalWrite(IN2_3, LOW); // M3 (Driver 3 - Pin 13)
  digitalWrite(IN1_4, HIGH); digitalWrite(IN2_4, LOW); // M4 (Driver 4 - Pin 11)

  // Démarrage direct à 100% de puissance
  analogWrite(ENA_1, VITESSE_MAX);
  analogWrite(ENA_2, VITESSE_MAX);
  analogWrite(ENA_3, VITESSE_MAX);
  analogWrite(ENA_4, VITESSE_MAX);
}

void loop() {
  // Les 4 moteurs tournent à 100% en continu
}