// ============================================================================
// TEST DES 4 CAPTEURS ULTRASONS (Schéma connecteur J7)
// ============================================================================
// Capteur 1 : TRIG1 = 30 | ECHO1 = 26
// Capteur 2 : TRIG2 = 31 | ECHO2 = 29
// Capteur 3 : TRIG3 = 32 | ECHO3 = 28
// Capteur 4 : TRIG4 = 33 | ECHO4 = 27

const byte TRIG_PINS[4] = {30, 31, 32, 33};
const byte ECHO_PINS[4] = {26, 29, 28, 27};

float lireDistanceCm(byte trigPin, byte echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Timeout de 25 ms (~4,2 m max)
  unsigned long duree = pulseIn(echoPin, HIGH, 25000);
  if (duree == 0) return -1.0;
  return (duree * 0.0343) / 2.0;
}

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < 4; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }
  Serial.println("=== TEST DES 4 CAPTEURS ULTRASONS ===");
}

void loop() {
  for (int i = 0; i < 4; i++) {
    float dist = lireDistanceCm(TRIG_PINS[i], ECHO_PINS[i]);

    Serial.print("Capteur ");
    Serial.print(i + 1);
    Serial.print(" (T");
    Serial.print(TRIG_PINS[i]);
    Serial.print("/E");
    Serial.print(ECHO_PINS[i]);
    Serial.print("): ");

    if (dist < 0) {
      Serial.print("Hors portee (-1)");
    } else {
      Serial.print(dist, 1);
      Serial.print(" cm");
    }

    if (i < 3) Serial.print("  |  ");
    delay(30); // Délai entre capteurs pour éviter les échos croisés
  }

  Serial.println();
  delay(200);
}
