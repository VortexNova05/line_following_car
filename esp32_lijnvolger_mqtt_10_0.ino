#include <ESP32Servo.h>
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>

//  WIFI 
const char* WIFI_SSID     = "ssid";
const char* WIFI_PASSWORD = "ww";

//  MQTT 
const char* MQTT_BROKER   = "192.168.0.238"; 
const int   MQTT_PORT     = 1883;
const char* VEHICLE_ID    = "robot01";         


char MQTT_TOPIC_TELEMETRY[60];
char MQTT_TOPIC_COMMAND[60];

const unsigned long TELEMETRY_INTERVAL = 1000; 
unsigned long vorigeTelemetrieTijd = 0;

WiFiClient   wifiClient;
PubSubClient mqttClient(wifiClient);

//  MOTOR PINNEN 
const int ENA = 21;
const int IN1 = 18;
const int IN2 = 19;
const int ENB = 20;
const int IN3 = 22;
const int IN4 = 23;

//  IR SENSOR PINNEN 
const int SENSOR_LINKS  = 4;
const int SENSOR_MIDDEN = 5;
const int SENSOR_RECHTS = 2;

const bool ZWART_IS_LOW = false;

//  SERVO & ULTRASOON 
const int SERVO_PIN  = 1;
const int TRIG_PIN   = 6;
const int ECHO_PIN   = 0;

const int   HOEK_MIN     = 30;
const int   HOEK_MAX     = 150;
const int   HOEK_START   = 90;
const int   STAP_DELAY   = 15;
const int   PWM_MIN_US   = 500;
const int   PWM_MAX_US   = 2500;
const float DREMPEL_CM   = 20.0;
const int   SCAN_STAPPEN = 13;

//  BATTERIJ 
const int   ADC_PIN      = 3;
const float R1           = 100000.0;
const float R2           =  21000.0;
const float DELER_RATIO  = (R1 + R2) / R2;
const float ADC_REF_V    = 3.3;
const int   ADC_BITS     = 4095;
const float V_VOLLEDIG   = 12.0;
const float V_30PCT      =  8.4;
const float V_10PCT      =  7.2;
const float V_MIN        =  6.0;
const unsigned long BATTERIJ_INTERVAL = 5000;

//  RGB LED 
const int     LED_PIN    = 8;
const int     NUM_LEDS   = 1;
const uint8_t HELDERHEID = 30;

//  DRUKKNOP 
const int KNOP_PIN = 15;
const unsigned long PAUZE_DUUR = 5000;

//  SNELHEDEN 
const int SNELHEID_RECHT  = 121;
const int SNELHEID_BOCHT  = 130;
const int SNELHEID_BINNEN = 0;

const int          SNELHEID_VERMIJD = 122;
const unsigned long BOCHT_TIJD      = 600;
const unsigned long BLINDRIJ_TIJD   = 300;
const unsigned long MAX_ZOEKTIJD    = 4000;

// Manoeuvre-constanten

const unsigned long DRAAI_90_TIJD   = 1145;   
const unsigned long DRAAI_130_TIJD  = 1655;  
const unsigned long VOORUIT_TIJD    = 1250;   

//  OBJECTEN 
Servo mijnServo;
Adafruit_NeoPixel rgbLed(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

//  GLOBALE STATUS 
int  huidigeHoek = HOEK_START;
unsigned long vorigeBatterijTijd = 0;

bool    inPauze    = false;
unsigned long pauzeStart = 0;

bool          vorigeKnopStatus = HIGH;
unsigned long vorigDebounce    = 0;
const unsigned long DEBOUNCE_MS = 50;

// Toestandsnamen voor MQTT
String huidigeToestand = "INIT";

// Laatste bekende afstand (voor telemetrie)
float laatstemAfstand = 999.0;

//  WIFI & MQTT
void verbindWifi() {
  Serial.print("[WIFI] Verbinden met ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\n[WIFI] Verbonden! IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\n[WIFI] Niet verbonden — door zonder WiFi.");
  }
}

// Callback: binnenkomende MQTT commando's
void mqttOnMessage(char* topic, byte* payload, unsigned int length) {
  String bericht = "";
  for (unsigned int i = 0; i < length; i++) {
    bericht += (char)payload[i];
  }

  Serial.print("[MQTT] Ontvangen: ");
  Serial.println(bericht);

  StaticJsonDocument<128> doc;
  DeserializationError err = deserializeJson(doc, bericht);
  if (err) {
    Serial.println("[MQTT] JSON parse fout");
    return;
  }

  const char* commando = doc["command"];
  if (!commando) return;

  if (strcmp(commando, "STOP") == 0) {
    if (!inPauze) {
      inPauze    = true;
      pauzeStart = millis();
      huidigeToestand = "PAUZE";
      Serial.println("[MQTT] STOP commando ontvangen → pauze gestart");
      stop();
    }
  } else if (strcmp(commando, "START") == 0) {
    if (inPauze) {
      inPauze = false;
      huidigeToestand = "LIJNVOLGEN";
      Serial.println("[MQTT] START commando ontvangen → pauze opgeheven");
    }
  }
}

void verbindMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;

  String clientId = "esp32-";
  clientId += String(VEHICLE_ID);

  if (!mqttClient.connected()) {
    Serial.print("[MQTT] Verbinden...");
    if (mqttClient.connect(clientId.c_str())) {
      Serial.println(" OK");
      mqttClient.subscribe(MQTT_TOPIC_COMMAND);
      Serial.print("[MQTT] Geabonneerd op: ");
      Serial.println(MQTT_TOPIC_COMMAND);
    } else {
      Serial.print(" mislukt, rc=");
      Serial.println(mqttClient.state());
    }
  }
}

void publiceerTelemetrie(float vBat, float afstand, String toestand) {
  if (!mqttClient.connected()) return;

  StaticJsonDocument<128> doc;
  doc["battery"]  = berekenPercentage(vBat);
  doc["distance"] = (afstand >= 999.0) ? -1 : afstand;
  doc["state"]    = toestand;

  char buffer[128];
  serializeJson(doc, buffer);

  mqttClient.publish(MQTT_TOPIC_TELEMETRY, buffer);
}

//  HULPFUNCTIES — SENSOR

bool opZwart(int pin) {
  int waarde = digitalRead(pin);
  return ZWART_IS_LOW ? (waarde == LOW) : (waarde == HIGH);
}

//  HULPFUNCTIES — KNOP
bool knopIngedrukt() {
  bool huidig = digitalRead(KNOP_PIN);

  if (huidig != vorigeKnopStatus) {
    vorigDebounce = millis();
  }

  bool resultaat = false;
  if ((millis() - vorigDebounce) > DEBOUNCE_MS) {
    if (huidig == LOW && vorigeKnopStatus == HIGH) {
      resultaat = true;
    }
  }

  vorigeKnopStatus = huidig;
  return resultaat;
}

bool verwerkPauze() {
  bool druk = knopIngedrukt();

  if (!inPauze) {
    if (druk) {
      inPauze    = true;
      pauzeStart = millis();
      huidigeToestand = "PAUZE";
      Serial.println("[KNOP] Pauze gestart (5 s)");
      stop();
    }
    return false;
  }

  if (druk) {
    inPauze = false;
    huidigeToestand = "LIJNVOLGEN";
    Serial.println("[KNOP] Pauze afgebroken → verder rijden");
    return false;
  }

  if (millis() - pauzeStart >= PAUZE_DUUR) {
    inPauze = false;
    huidigeToestand = "LIJNVOLGEN";
    Serial.println("[KNOP] Pauze voorbij → verder rijden");
    return false;
  }

  return true;
}

//  MOTOR FUNCTIES
void motorLinks(int snelheid, bool vooruit) {
  digitalWrite(IN1, vooruit ? HIGH : LOW);
  digitalWrite(IN2, vooruit ? LOW  : HIGH);
  analogWrite(ENA, snelheid);
}

void motorRechts(int snelheid, bool vooruit) {
  digitalWrite(IN3, vooruit ? HIGH  : LOW);
  digitalWrite(IN4, vooruit ? LOW : HIGH);
  analogWrite(ENB, snelheid);
}

void stop() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

//  ULTRASOON
float meetAfstand() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duur = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duur == 0 || duur > 25000) return 999.0;
  return duur * 0.0343 / 2.0;
}

//  SERVO
void beweegNaar(int vanHoek, int naarHoek) {
  if (vanHoek < naarHoek) {
    for (int h = vanHoek; h <= naarHoek; h++) {
      mijnServo.write(h);
      delay(STAP_DELAY);
    }
  } else {
    for (int h = vanHoek; h >= naarHoek; h--) {
      mijnServo.write(h);
      delay(STAP_DELAY);
    }
  }
}

int scanOmgeving() {
  Serial.println("[SCAN] Omgeving scannen...");

  int   besteHoek    = HOEK_START;
  float besteAfstand = 0;
  int   stapGrootte  = (HOEK_MAX - HOEK_MIN) / (SCAN_STAPPEN - 1);

  for (int i = 0; i < SCAN_STAPPEN; i++) {
    int hoek = HOEK_MIN + i * stapGrootte;
    mijnServo.write(hoek);
    delay(200);

    float afstand = meetAfstand();

    Serial.print("  Hoek: ");   Serial.print(hoek);
    Serial.print("°  →  ");
    if (afstand >= 999.0) Serial.println("> bereik");
    else { Serial.print(afstand, 1); Serial.println(" cm"); }

    if (afstand > besteAfstand) {
      besteAfstand = afstand;
      besteHoek    = hoek;
    }
  }

  return besteHoek;
}

void vermijdObject() {
  Serial.println("[OBJ] Object op 20 cm! Manoeuvre starten...");
  huidigeToestand = "OBJECTVERMIJDING";
  stop();
  delay(300);

  const int SCAN_STAP = 15;

  float somLinks  = 0; int aantalLinks  = 0;
  float somRechts = 0; int aantalRechts = 0;

  beweegNaar(huidigeHoek, HOEK_MIN);  // start bij 30°
  delay(200);

  Serial.println("[OBJ] Sweep 30°→150° in stappen van 15°:");
  for (int hoek = HOEK_MIN; hoek <= HOEK_MAX; hoek += SCAN_STAP) {
    mijnServo.write(hoek);
    delay(150);
    float afstand = meetAfstand();
    float waarde  = (afstand >= 999.0) ? 200.0 : afstand;  

    Serial.print("  "); Serial.print(hoek); Serial.print("°: ");
    if (afstand >= 999.0) Serial.println(">bereik");
    else { Serial.print(afstand, 1); Serial.println(" cm"); }

    if (hoek < HOEK_START) {       // rechts van midden
      somRechts += waarde; aantalRechts++;
    } else if (hoek > HOEK_START) { // links van midden
      somLinks  += waarde; aantalLinks++;
    }
  }

  beweegNaar(HOEK_MAX, HOEK_START);
  huidigeHoek = HOEK_START;
  delay(200);

  float gemLinks  = (aantalLinks  > 0) ? somLinks  / aantalLinks  : 0;
  float gemRechts = (aantalRechts > 0) ? somRechts / aantalRechts : 0;

  bool uitwijkLinks = (gemLinks >= gemRechts);
  Serial.print("[OBJ] Gemiddeld links: ");  Serial.print(gemLinks,  1); Serial.println(" cm");
  Serial.print("[OBJ] Gemiddeld rechts: "); Serial.print(gemRechts, 1); Serial.println(" cm");
  Serial.print("[OBJ] Uitwijkrichting: ");
  Serial.println(uitwijkLinks ? "LINKS" : "RECHTS");

  Serial.println("[OBJ] Draaien 90° uitwijkrichting...");
  if (uitwijkLinks) {
    motorLinks (SNELHEID_BINNEN,  true);
    motorRechts(SNELHEID_VERMIJD, true);
  } else {
    motorLinks (SNELHEID_VERMIJD, true);
    motorRechts(SNELHEID_BINNEN,  true);
  }
  delay(DRAAI_90_TIJD);
  stop();
  delay(150);

  Serial.println("[OBJ] Rechtdoor rijden langs object (500 ms)...");
  motorLinks (SNELHEID_VERMIJD, true);
  motorRechts(SNELHEID_VERMIJD, true);
  delay(VOORUIT_TIJD);
  stop();
  delay(150);

  Serial.println("[OBJ] Terugdraaien 130° naar lijn...");
  if (uitwijkLinks) {
    motorLinks (SNELHEID_VERMIJD, true);
    motorRechts(SNELHEID_BINNEN,  true);
  } else {
    motorLinks (SNELHEID_BINNEN,  true);
    motorRechts(SNELHEID_VERMIJD, true);
  }
  delay(DRAAI_130_TIJD);
  stop();
  delay(150);

  Serial.println("[OBJ] Zoeken naar lijn...");
  motorLinks (SNELHEID_VERMIJD, true);
  motorRechts(SNELHEID_VERMIJD, true);

  unsigned long zoekStart = millis();
  while (!opZwart(SENSOR_MIDDEN) && (millis() - zoekStart < MAX_ZOEKTIJD)) {
  }

  stop();

  if (opZwart(SENSOR_MIDDEN)) {
    Serial.println("[OBJ] Lijn teruggevonden!");
  } else {
    Serial.println("[OBJ] Timeout — lijn niet gevonden, hervat toch.");
  }

  huidigeToestand = "LIJNVOLGEN";
  Serial.println("[OBJ] Manoeuvre klaar, hervat lijnvolgen.");
  delay(200);
}

//  LIJNVOLGEN
void lijnvolgenStap() {
  bool links  = opZwart(SENSOR_LINKS);
  bool midden = opZwart(SENSOR_MIDDEN);
  bool rechts = opZwart(SENSOR_RECHTS);

  if (links && midden && rechts) {
    huidigeToestand = "KRUISPUNT";
    stop();
    delay(3000);
    
    motorLinks (SNELHEID_RECHT, true);
    motorRechts(SNELHEID_RECHT, true);
    delay(400);                       // Rijd even door om de dwarslijn te verlaten
    huidigeToestand = "LIJNVOLGEN";
    return;
  }

  if (!links && midden && !rechts) {
    huidigeToestand = "LIJNVOLGEN";
    motorLinks (SNELHEID_RECHT, true);
    motorRechts(SNELHEID_RECHT, true);
    return;
  }

  if (links && !rechts) {             // Lijn ligt links → stuur naar links
    huidigeToestand = "BOCHT_LINKS";
    motorLinks (SNELHEID_BOCHT,  true);
    motorRechts(SNELHEID_BINNEN, true);
    return;
  }

  if (rechts && !links) {
    // Lijn ligt rechts → stuur naar rechts
    huidigeToestand = "BOCHT_RECHTS";
    motorLinks (SNELHEID_BINNEN, true);
    motorRechts(SNELHEID_BOCHT,  true);
    return;
  }

  huidigeToestand = "GEEN_LIJN";
  stop();
}

//  BATTERIJ
float leesBatterijSpanning() {
  const int SAMPLES = 16;
  long som = 0;
  for (int i = 0; i < SAMPLES; i++) {
    som += analogRead(ADC_PIN);
    delayMicroseconds(100);
  }
  float gemiddeld = (float)som / SAMPLES;
  float vAdc = (gemiddeld / ADC_BITS) * ADC_REF_V;
  return vAdc * DELER_RATIO;
}

int berekenPercentage(float vBat) {
  if (vBat >= V_VOLLEDIG) return 100;
  if (vBat <= V_MIN)      return 0;
  return (int)(((vBat - V_MIN) / (V_VOLLEDIG - V_MIN)) * 100.0);
}

void setLedKleur(uint8_t r, uint8_t g, uint8_t b) {
  rgbLed.setPixelColor(0, rgbLed.Color(r, g, b));
  rgbLed.show();
}

void werkLedBij(float vBat) {
  if      (vBat <= V_10PCT) setLedKleur(HELDERHEID, 0,          0);
  else if (vBat <= V_30PCT) setLedKleur(HELDERHEID, HELDERHEID, 0);
  else                      setLedKleur(0,          HELDERHEID, 0);
}

//  SETUP
void setup() {
  Serial.begin(115200);
  Serial.println("=== Lijnvolger + Objectvermijding + MQTT gestart ===");

  // Stel MQTT topics samen
  snprintf(MQTT_TOPIC_TELEMETRY, sizeof(MQTT_TOPIC_TELEMETRY),
           "mb/vehicle/%s/telemetry", VEHICLE_ID);
  snprintf(MQTT_TOPIC_COMMAND, sizeof(MQTT_TOPIC_COMMAND),
           "mb/vehicle/%s/command", VEHICLE_ID);

  // Motoren
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);

  // IR-sensoren
  pinMode(SENSOR_LINKS,  INPUT);
  pinMode(SENSOR_MIDDEN, INPUT);
  pinMode(SENSOR_RECHTS, INPUT);

  // Ultrasoon
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Drukknop
  pinMode(KNOP_PIN, INPUT_PULLUP);

  // Servo
  ESP32PWM::allocateTimer(0);
  mijnServo.setPeriodHertz(50);
  mijnServo.attach(SERVO_PIN, PWM_MIN_US, PWM_MAX_US);
  mijnServo.write(HOEK_START);
  Serial.println("Servo op 90°");

  // ADC
  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);
  pinMode(ADC_PIN, INPUT);

  // RGB LED
  rgbLed.begin();
  rgbLed.clear();
  rgbLed.show();

  // WiFi verbinden
  verbindWifi();

  // MQTT configureren
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttOnMessage);
  verbindMqtt();

  // Eerste batterijmeting
  float vBat = leesBatterijSpanning();
  werkLedBij(vBat);
  Serial.print("Batterij: "); Serial.print(vBat, 2);
  Serial.print(" V  |  ~"); Serial.print(berekenPercentage(vBat));
  Serial.println(" %");

  huidigeToestand = "LIJNVOLGEN";
  stop();
  delay(2000);
}

//  HOOFDLUS
void loop() {
  unsigned long nu = millis();

  // 0. MQTT verbinding onderhouden
  if (WiFi.status() == WL_CONNECTED) {
    if (!mqttClient.connected()) {
      verbindMqtt();
    }
    mqttClient.loop();
  }

  // 1. Batterij check
  float vBat = 0;
  if (nu - vorigeBatterijTijd >= BATTERIJ_INTERVAL) {
    vorigeBatterijTijd = nu;
    vBat = leesBatterijSpanning();
    werkLedBij(vBat);
    Serial.print("[BAT] ");
    Serial.print(vBat, 2); Serial.print(" V  ~");
    Serial.print(berekenPercentage(vBat)); Serial.print("%  ");
    if      (vBat <= V_10PCT) Serial.println("KRITIEK");
    else if (vBat <= V_30PCT) Serial.println("LAAG");
    else                      Serial.println("OK");
  } else {
    vBat = (analogRead(ADC_PIN) / (float)ADC_BITS) * ADC_REF_V * DELER_RATIO;
  }

  // 1b. Telemetrie publiceren 
  if (nu - vorigeTelemetrieTijd >= TELEMETRY_INTERVAL) {
    vorigeTelemetrieTijd = nu;
    publiceerTelemetrie(vBat, laatstemAfstand, huidigeToestand);
  }

  // 2. Pauzeknop verwerken 
  if (verwerkPauze()) {
    stop();
    return;
  }

  // 3. Ultrasoon: object check 
  float afstand = meetAfstand();
  laatstemAfstand = afstand;

  if (afstand < DREMPEL_CM) {
    vermijdObject();
    return;
  }

  // 4. Lijnvolgen 
  lijnvolgenStap();
}
