const byte pinEncoder = 19; // INT4
volatile unsigned long tics = 0;

void setup() {
  Serial.begin(9600);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(pinEncoder, INPUT_PULLUP);

  // Interruption matérielle INT4 sur D19
  attachInterrupt(digitalPinToInterrupt(pinEncoder), []() {
    tics++;
  }, RISING);

  Serial.println("--- TEST ENCODEUR SUR D19 ---");
}

void loop() {
  static unsigned long chrono = 0;
  if (millis() - chrono >= 150) {
    chrono = millis();

    // Fait clignoter la LED pour prouver que la loop tourne
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));

    Serial.print("Etat D19: "); Serial.print(digitalRead(pinEncoder));
    Serial.print(" | Total Tics: "); Serial.println(tics);
  }
}