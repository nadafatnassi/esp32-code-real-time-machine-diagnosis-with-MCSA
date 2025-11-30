#include <WiFi.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <arduinoFFT.h>

// -------------------- USER CONFIG --------------------
const char* ssid = "IEEE";
const char* password = "";
const char* mqtt_server = "172.18.173.7";
const char* mqtt_topic = "industrial/machine/status";

// Thresholds
const float TEMP_THRESHOLD_C = 80.0;
const int MQ_PPM_THRESHOLD = 1000;
const bool PRINT_SERIAL = true;

// -------------------- PINS --------------------
#define DHTPIN 5           // DHT22 data pin
#define DHTTYPE DHT22
#define VIB_PIN 18         // SW-420 digital pin
#define MQ_PIN 19          // MQ-135 analog pin
//mcsa things
#define SAMPLE_RATE 4000
#define SUPPLY_FREQ 50
#define POLE_PAIRS 2
#define SLIP 0.05
#define SAMPLES 64
#define SAMPLING_FREQUENCY 4000

int N_list[] = {1, 3, 5};
int K_list[] = {1, 3};
int R_list[] = {1, 2};

double vReal[SAMPLES];
double vImag[SAMPLES];
ArduinoFFT<double> FFT(vReal, vImag, SAMPLES, SAMPLING_FREQUENCY);
// ----- PARAMETERS MQ-135 -----
const float MQ_RL = 20.0;   // kΩ
float MQ_Ro = 10.0;         // will be recalibrated

// ADC parameters (ESP32)
const float ADC_MAX = 4095.0; // 12-bit ADC
const float SENSOR_VCC = 5.0; // MQ-135 powered at 5V
const float ADC_VREF = 3.3;   // ESP32 ADC reference (approximate)

// Sampling
const int MQ_AVG_SAMPLES = 20;
const int MQ_CAL_SAMPLES = 50;

// Gas coefficients (example for CO2, adjust if needed)
double coef_a = -0.42;
double coef_b = 3.00;

// Gas name
String GAS_NAME = "CO2";

// -------------------- OBJECTS --------------------
WiFiClient espClient;
PubSubClient client(espClient);
DHT dht(DHTPIN, DHTTYPE);

// -------------------- FUNCTIONS --------------------

// Connect WiFi
void connectWiFi() {
WiFi.begin(ssid,password);
while(WiFi.status() != WL_CONNECTED) {
delay(500);
if(PRINT_SERIAL) Serial.print(".");
}
if(PRINT_SERIAL) Serial.println("\nWiFi connected.");
}

// Reconnect MQTT
void reconnectMQTT() {
while(!client.connected()){
if(client.connect("ESP32Client")){
if(PRINT_SERIAL) Serial.println("MQTT connected");
} else {
if(PRINT_SERIAL) {
Serial.print("failed, rc=");
Serial.println(client.state());
}
delay(1000);
}
}
}

// Acquire DHT22
float readTemperature() {
float t = dht.readTemperature();
if (isnan(t)) return 0;
return t;
}
float readHumidity() {
float h = dht.readHumidity();
if (isnan(h)) return 0;
return h;
}

// Acquire vibration
bool readVibration() {
return digitalRead(VIB_PIN) == HIGH;
}

// -------------------- MQ FUNCTIONS --------------------

// Read sensor resistance Rs
float readMQ_Rs() {
  long sum = 0;
  for (int i = 0; i < MQ_AVG_SAMPLES; i++) {
    sum += analogRead(MQ_PIN);
    delay(20);
  }

  float raw = float(sum) / MQ_AVG_SAMPLES;
  float vSensor = (raw / ADC_MAX) * SENSOR_VCC;

  if (vSensor < 0.05) return 99999.0;

  float Rs = ((SENSOR_VCC - vSensor) * MQ_RL) / vSensor;
  return Rs;
}

// Calibrate Ro in clean air
void calibrateMQRo() {
  float val = 0;
  Serial.println("Calibrating MQ-135 in clean air...");
  for (int i = 0; i < MQ_CAL_SAMPLES; i++) {
    val += readMQ_Rs();
    delay(500);
  }
  val /= MQ_CAL_SAMPLES;

  float clean_air_factor = 3.8; // MQ-135 clean air factor
  MQ_Ro = val / clean_air_factor;

  Serial.print("Calibration done. Ro = ");
  Serial.print(MQ_Ro, 2);
  Serial.println(" kΩ");
}

// Convert Rs to PPM
float mqRsToPPM(float Rs_kOhm) {
  float ratio = Rs_kOhm / MQ_Ro;
  double log10ppm = coef_a * log10(ratio) + coef_b;
  double ppm = pow(10, log10ppm);
  return ppm;
}

// -------------------- INTEGRATED FUNCTION --------------------
float readGas() {
  float Rs = readMQ_Rs();
  float ppm = mqRsToPPM(Rs);

 
  return ppm;
}

// Fake current data for MCSA (0–10A)
float* readCurrents() {
static float currents[4];
for(int i=0;i<4;i++) currents[i] = random(0,1000)/100.0;
return currents;
}

// Health analysis function (MCSA)
String analyzeHealth(float* currents) {
String status = "";
// Example: detect 4 defects based on current frequencies (simplified)
for(int i=0;i<4;i++){
if(currents[i] > 8.0) status += "Overcurrent ch"+String(i+1)+"; ";


// e.g., if freq_i == known_defect -> status += defect_name
}
String result=analyzeMCSA(currents);
status += result;
return status;
}
String analyzeMCSA(float* currents) {

    float I = currents[0];

    for (int i = 0; i < SAMPLES; i++) {
        vReal[i] = I * sin(2 * PI * 50 * (i / (float)SAMPLING_FREQUENCY));
        vImag[i] = 0;
    }

    FFT.windowing(vReal, SAMPLES, FFT_WIN_TYP_BLACKMAN, FFT_FORWARD);
    FFT.compute(vReal, vImag, SAMPLES, FFT_FORWARD);
    FFT.complexToMagnitude(vReal, vImag, SAMPLES);

    double freqRes = SAMPLE_RATE / (double)SAMPLES;

    auto hasPeakNear = [&](double f) {
        int idx = (int)round(f / freqRes);
        if (idx < 0 || idx >= SAMPLES / 2) return false;
        double mag = vReal[idx];
        double supplyMag = vReal[(int)(SUPPLY_FREQ / freqRes)];
        return (mag > 0.05 * supplyMag);
    };

    // --- PRIORITY 1: STATOR SHORT ---
    for (int iN = 0; iN < sizeof(N_list)/sizeof(N_list[0]); iN++) {
        for (int iK = 0; iK < sizeof(K_list)/sizeof(K_list[0]); iK++) {
            double base = (N_list[iN] / (double)POLE_PAIRS) * (1 - SLIP);
            double f_pos = (base + K_list[iK]) * SUPPLY_FREQ;
            if (f_pos > 0 && hasPeakNear(f_pos))
                return "Stator short-circuit";
        }
    }

    // --- PRIORITY 2: BROKEN BAR ---
    double f_b1 = SUPPLY_FREQ * (1 + 2 * SLIP);
    double f_b2 = SUPPLY_FREQ * (1 - 2 * SLIP);
    if (hasPeakNear(f_b1)) return "Broken bar";
    if (hasPeakNear(f_b2)) return "Broken bar";

    // --- PRIORITY 3: ECCENTRICITY ---
    for (int iR = 0; iR < sizeof(R_list)/sizeof(R_list[0]); iR++) {
        double f_exc = R_list[iR] * SUPPLY_FREQ;
        if (f_exc > 0 && hasPeakNear(f_exc))
            return "Eccentricity";
    }

    return "Healthy";
}


//vibration alaysis 
int analyzeVibration(int vibrationPin) {
    static unsigned long vibStart = 0;
    static bool wasVibrating = false;

    int vib = digitalRead(vibrationPin);

    if (vib == HIGH) {
        if (!wasVibrating) {  
            vibStart = millis(); // start timing
            wasVibrating = true;
        }

        // if vibration lasts more than 200 ms → abnormal
        if (millis() - vibStart > 200) {
            return 0;
        }
    } else {
        wasVibrating = false;
    }

    return 1;
}
// -------------------- SETUP --------------------
void setup() {
Serial.begin(9600);
connectWiFi();
client.setServer(mqtt_server,1883);
dht.begin();
pinMode(VIB_PIN, INPUT);
}


void loop() {
if(!client.connected()) reconnectMQTT();
client.loop();

// Acquire sensor data
float temp = readTemperature();
float hum = readHumidity();
bool vib = readVibration();
float gas = readGas();
float* currents = readCurrents();

// Health analysis


//client.publish("current_health",analyzeHealth(currents));
String health_status=(analyzeHealth(currents));
// Check other thresholds
if (temp > TEMP_THRESHOLD_C) health_status+= "overheating;" ;
if(analyzeVibration(VIB_PIN)==0) health_status += "Abnormal vibration detected";
//analyzeVibration(VIB_PIN)==0 ? client.publish("vibration_health","Abnormal vibration detected") : client.publish("vibration_health","");
if(gas > MQ_PPM_THRESHOLD) health_status += "Gas leak detected ";
//gas > MQ_PPM_THRESHOLD ? client.publish("gas_health","Gas leak detected") : client.publish("gas_health","");*/


// Build JSON payload
String payload = "{";
payload += "\"temperature\":" + String(temp) + ",";
payload += "\"humidity\":" + String(hum) + ",";
payload += "\"vibration\":" + String(vib) + ",";
payload += "\"gas\":" + String(gas) + ",";
payload += "\"current1\":" + String(currents[0]) + ",";
payload += "\"current2\":" + String(currents[1]) + ",";
payload += "\"current3\":" + String(currents[2]) + ",";
payload += "\"current4\":" + String(currents[3]) + ",";
payload += "\"health_status\":\"" + health_status + "\""; payload += "}";




// Publish via MQTT
client.publish(mqtt_topic,payload.c_str());


delay(500);
}
