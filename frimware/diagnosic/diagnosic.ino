void setup() {

  Serial.begin(115200);

  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
}

void loop() {

  Serial.print("L AO: ");
  Serial.print(analogRead(A1));

  Serial.print("  L DO: ");
  Serial.print(digitalRead(2));

  Serial.print("  R AO: ");
  Serial.print(analogRead(A2));

  Serial.print("  R DO: ");
  Serial.println(digitalRead(3));

  delay(200);
}
