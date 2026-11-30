// ============================================================
// ARDUINO GIGA R1 - PEM ELECTROLYZER SIMULATOR AND CONTROLLER
// Local PEM plant simulation with MQTT dashboard communications
// ============================================================

#include <Wire.h>
#include "RTClib.h"
#include <WiFi.h>
#include <ArduinoJson.h>
#include <math.h>

#define MQTT_MAX_PACKET_SIZE 2048
#include <PubSubClient.h>

// ========== HARDWARE DEFINITIONS ==========
#define BAT_PIN A0
#define TEMP_SENSOR A1
#define VOLTAGE_SENSOR A2
#define CURRENT_SENSOR A3
#define GRID_RELAY 8
#define PV_RELAY 9
#define BUZZER_PIN 7

// Override these if the IDs in the Nextion HMI project differ.
#ifndef NEXTION_START_BUTTON_ID
#define NEXTION_START_BUTTON_ID 16
#endif
#ifndef NEXTION_POWER_BUTTON_ID
#define NEXTION_POWER_BUTTON_ID 15
#endif
#ifndef NEXTION_STOP_BUTTON_ID
#define NEXTION_STOP_BUTTON_ID 13
#endif
#ifndef NEXTION_AUTO_BUTTON_ID
#define NEXTION_AUTO_BUTTON_ID 2
#endif
#ifndef NEXTION_MANUAL_BUTTON_ID
#define NEXTION_MANUAL_BUTTON_ID 17
#endif
#ifndef NEXTION_MPC_BUTTON_ID
#define NEXTION_MPC_BUTTON_ID 4
#endif
#ifndef NEXTION_ECONOMIC_BUTTON_ID
#define NEXTION_ECONOMIC_BUTTON_ID 5
#endif

// ========== NETWORK CONFIGURATION ==========
const char* ssid = "Galaxy A14 FD8D";
const char* password = "qwertyzxcvbnm";

const char* mqttBroker = "broker.hivemq.com";
const int mqttPort = 1883;
const char* mqttClientId = "arduino_pem_giga_industrial";

// ========== HARDWARE SERIAL PORTS ==========
HardwareSerial &simSerial = Serial2;   // GSM Module on D19/D18
HardwareSerial &nexSerial = Serial3;   // Nextion HMI on D17/D16

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
RTC_DS3231 rtc;

// ========== SIMULATION TOPICS ==========
const char* T_SIM_STATE = "pem/sim/state";

// ========== GSM / GPRS ==========
bool gsmConnected = false;
bool usingGSM = false;
bool gsmInitialized = false;
const uint32_t gsmBaud = 115200;
unsigned long lastGsmCheckup = 0;
const unsigned long GSM_CHECKUP_MS = 10000;

// ========== TIMING ==========
unsigned long lastFullUpdate = 0;
unsigned long lastMqttUpdate = 0;
unsigned long lastSafetyCheck = 0;
unsigned long lastMPCUpdate = 0;
unsigned long lastEfficiencyUpdate = 0;
unsigned long lastNextionHeartbeat = 0;
unsigned long lastNextionInit = 0;
unsigned long lastSliderUpdate = 0;
unsigned long lastStatusUpdate = 0;
unsigned long lastPage1Update = 0;
unsigned long lastPage2Update = 0;

const unsigned long FULL_UPDATE_MS = 5000;
const unsigned long MQTT_UPDATE_MS = 1000;
const unsigned long SAFETY_CHECK_MS = 500;
const unsigned long MPC_UPDATE_MS = 100;
const unsigned long EFFICIENCY_UPDATE_MS = 2000;
const unsigned long NEXTION_HEARTBEAT_MS = 1000;
const unsigned long NEXTION_INIT_RETRY_MS = 2000;
const unsigned long NEXTION_BOOT_SETTLE_MS = 500;
const unsigned long SLIDER_UPDATE_MS = 100;
const unsigned long STATUS_UPDATE_MS = 3000;
const unsigned long PAGE1_UPDATE_MS = 2000;
const unsigned long PAGE2_UPDATE_MS = 2000;
const unsigned long SIM_STEP_MS    = 1000;

// ========== STATE MACHINE ==========
enum SystemMode { MODE_NONE, MODE_AUTO, MODE_MANUAL, MODE_MPC, MODE_ECONOMIC };
enum SystemState { STATE_WAITING, STATE_STARTING, STATE_RUNNING, STATE_STOPPING, STATE_STOPPED };
enum NextionPage { PAGE_0 = 0, PAGE_1 = 1, PAGE_2 = 2 };
enum NextionAction { ACTION_POWER, ACTION_START, ACTION_STOP, ACTION_AUTO, ACTION_MANUAL, ACTION_MPC, ACTION_ECONOMIC };

SystemMode systemMode = MODE_NONE;
SystemState systemState = STATE_WAITING;
NextionPage currentPage = PAGE_0;
unsigned long stateStartTime = 0;
const unsigned long START_DELAY = 2000;
const unsigned long STOP_DELAY = 2000;

// ========== CONNECTIVITY ==========
bool wifiOK = false;
bool gsmOK = false;
bool mqttConnected = false;
int gsmRssiRaw = 99;
bool nextionActive = false;
bool nextionInitialized = false;
bool nextionInitPending = false;

// ========== CONTROL ==========
float prodRateSetpoint = 30.0f;
int prodRateSetpointInt = 30;
float mpcOptimalCurrent = 150.0f;
float appliedCurrent = 150.0f;
float manualCurrentSetpoint = 150.0f;
bool sliderMoved = false;
bool mpcControlActive = false;

// ========== GAUGE ==========
const char gaugeMap[72] = "()*+,-./0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_abcdefghijklmno";
float smoothEfficiency = 0.0f;

// ========== POWER ==========
struct PowerConfig {
  String source = "auto";
  float gridRatio = 0.5;
  float pvRatio = 0.5;
  bool gridAvailable = true;
  bool pvAvailable = true;
  float gridPrice = 0.15;
  float pvPrice = 0.05;
} powerConfig;

// ========== MPC (classic model-based path, unchanged) ==========
const int MPC_HORIZON = 5;
const float MPC_SAMPLE_TIME = 0.1;
float mpcStates[MPC_HORIZON] = {0};
float mpcControls[MPC_HORIZON] = {0};
float mpcReference[MPC_HORIZON] = {0};
const float A_MATRIX = 0.95;
const float B_MATRIX = 0.8;
const float C_MATRIX = 1.0;
const float Q_WEIGHT = 10.0;
const float R_WEIGHT = 1.0;
const float S_WEIGHT = 100.0;

// ========== SAFETY ==========
const float MAX_CURRENT = 200.0f;
const float MIN_CURRENT = 100.0f;
const float MAX_TEMPERATURE = 80.0f;
const float MIN_O2_PURITY = 99.0f;
const float MAX_VOLTAGE = 45.0f;

// ========== HIERARCHICAL CONTROL (legacy % path) ==========
bool upperHierarchicalActive = false;
String upperControllerVariant = "UNKNOWN";
float upperProductionSetpoint = 30.0f;
unsigned long upperCommandTimestamp = 0;
const float LOWER_H2_PRODUCTION_AT_MAX_CURRENT = MAX_CURRENT * 0.00042f;

// ========== LOCAL STACK MODEL ==========
struct HilDesign {
  bool  valid             = true;
  float A_cell_cm2        = 500.0;
  int   N_cells           = 200;
  float T_C               = 65.0;
  float P_Pa              = 15e5;
  float J_Apm2            = 10000.0;
  float demand_Lpm        = 340.0;
  float pv_capacity_kw    = 250.0;
  float grid_max_kw       = 200.0;
  float storage_max_L     = 2000.0;
  float storage_init_L    = 1500.0;
  float storage_reserve_L = 600.0;
  float Jmin_Apm2         = 1000.0;
  float Jmax_Apm2         = 20000.0;
} hilDesign;

struct HilUpperCmd {
  float J_Apm2   = 10000.0;
  bool  fresh    = false;
  uint32_t step  = 0;
} hilUpper;

struct HilSensors {
  float V_cell     = 1.85;
  float I_stack    = 0.0;
  float P_kW       = 0.0;
  float O2_Lpm     = 0.0;
  float H2_kg_s    = 0.0;
  float eff_pct    = 0.0;
  float T_C        = 65.0;
  float storage_L  = 1500.0;
  float health_pct = 100.0;
} hilSensors;

float    hil_last_J          = 10000.0;
float    hil_storage_L       = 1500.0;
uint32_t hil_step_no         = 0;
unsigned long hil_last_step_ms = 0;
unsigned long hil_last_pub_ms  = 0;

// ========== SENSORS ==========
float cellTemperature = 65.0f;
float stackVoltage = 38.0f;
float stackCurrent = 150.0f;
float o2Purity = 99.5f;
float h2ProductionRate = 0.0f;
float o2ProductionRate = 0.0f;

// Page 1 sensors
float waterTempSensor = 25.0f;
float h2TempSensor = 30.0f;
float o2TempSensor = 28.0f;
float cellStackTemp = 65.0f;
float heaterTempSensor = 40.0f;
float stackPressureCable = 2.5f;
float waterInletPressure = 3.2f;
float stackPressureSensor = 2.8f;

// Page 2 sensors
float waterConductivity = 0.5f;
float waterLevelSensor = 75.0f;
float waterFlow = 2.5f;
float mq8H2Sensor = 50.0f;
float heaterTempSensor2 = 40.0f;
float o2SensorStack = 85.0f;
float o2SensorStorage = 90.0f;

// ========== ADC ==========
const int ADC_BITS = 12;
const float ADC_REF_VOLTAGE = 3.3f;
const float R_TOP = 1000000.0f;
const float R_BOTTOM = 100000.0f;
const float VOLTAGE_DIVIDER_FACTOR = (R_TOP + R_BOTTOM) / R_BOTTOM;

// ========== WATER TANK ==========
float water_tank = 100.0f;
const float water_tank_initial = 100.0f;
const float water_low_threshold = 10.0f;
const float water_emergency_threshold = 5.0f;
float water_consumption_scale = 100.0f;
const float liters_per_s_per_A = 18.015f / (2.0f * 96485.0f * 1000.0f);
bool water_alert_published = false;

// ========== PAGE TRACKING ==========
bool page0Initialized = false;
bool page1Initialized = false;
bool page2Initialized = false;

// ========== MPC CLASS (classic) ==========
class IndustrialMPC {
private:
    float states[MPC_HORIZON];
    float controls[MPC_HORIZON];
    float reference[MPC_HORIZON];
public:
    IndustrialMPC() {
        for(int i = 0; i < MPC_HORIZON; i++) {
            states[i] = 0.0f;
            controls[i] = 0.0f;
            reference[i] = 0.0f;
        }
    }
    void setReference(float setpoint) {
        for(int i = 0; i < MPC_HORIZON; i++) {
            reference[i] = setpoint;
        }
    }
    float computeControl(float currentState, float previousControl, PowerConfig power) {
        float optimalControl = previousControl;
        float minCost = 1e9;
        for(float u = max(MIN_CURRENT, previousControl - 20.0f); 
            u <= min(MAX_CURRENT, previousControl + 20.0f); 
            u += 5.0f) {
            float cost = evaluateCost(currentState, u, power);
            if(cost < minCost) {
                minCost = cost;
                optimalControl = u;
            }
        }
        return optimalControl;
    }
private:
    float evaluateCost(float currentState, float control, PowerConfig power) {
        float totalCost = 0.0f;
        float state = currentState;
        for(int k = 0; k < MPC_HORIZON; k++) {
            state = A_MATRIX * state + B_MATRIX * control;
            float trackingError = state - reference[k];
            totalCost += Q_WEIGHT * trackingError * trackingError;
            if(k > 0) {
                float powerCost = control * 1.8 * (power.gridRatio * power.gridPrice + power.pvRatio * power.pvPrice) / 1000.0;
                totalCost += R_WEIGHT * control * control + powerCost * 10.0;
            }
        }
        float terminalError = state - reference[MPC_HORIZON-1];
        totalCost += S_WEIGHT * terminalError * terminalError;
        return totalCost;
    }
    float max(float a, float b) { return (a > b) ? a : b; }
    float min(float a, float b) { return (a < b) ? a : b; }
};

IndustrialMPC industrialMPC;

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void sendToNextion(const char *fmt, ...);
void setText(const char *component, const char *txt);
void setText(const char *component, String s);
void setNumber(const char *component, int val);
void updateSystemStateOnHMI();
void updatePowerRelays();
void triggerEmergencyShutdown(const char* reason);
void updateEfficiencyValue();
void updatePage0Content();
void updatePage1Content();
void updatePage2Content();
void updateBatteryOnHMI();
void updateSliderOnHMI();
void updateEfficiencyOnHMI();
void updatePage1Sensors();
void updatePage2Sensors();
void initNextionDisplay();
void nextionHeartbeat();
void switchToPage(NextionPage page);
void ensureWiFiConnected();
void updateWiFiVisual();
void updateGsmSignal();
void ensureMQTTConnected();
void setupMQTT();
void mqttCallback(char* topic, byte* payload, unsigned int length);
void sendMQTTData();
void sendStatusHeartbeat();
void readAllSensors();
void enforceSafetyConstraints();
void performSafetyCheck();
void applyCurrent(float current);
void handleMPCControl();
void publishLowerControl();
bool connectGPRS();
void ensureGSMConnected();
void ensureConnectivity();
void checkGSMStatus();
void sendDataViaGSMHTTP();
float readBatteryVoltage();
float smoothBatteryVoltage();
int batteryPercentFromVoltage(float v);
float readCellTemperature();
float readStackVoltage();
float readStackCurrent();
float readO2Purity();
float runIndustrialMPC();
int extractFirstInt(const String &s);
void handleNextionInput();
void handleNextionTouch(uint8_t pageId, uint8_t componentId, uint8_t event);
void handleNextionTextCommand(String command);
void applyNextionAction(uint8_t componentId);
void applyControlCommand(NextionAction action);
const char* getLinkStatus();

// ---- Local PEM simulation ----
void hilPublishSensors();
float hil_applySafety(float J);
float hil_o2Lpm(float J, float T_C, float deg);
float hil_powerKW(float J, float T_C, float deg);
void hil_runStep();


// ============================================================
//  printf-style helper for GIGA (mbed UART has no .printf)
// ============================================================
void serialPrintf(const char *fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.print(buf);
}
// ====== HELPER: sanitize string ======
String sanitizeString(String input) {
    input.trim();
    input.replace("\r", "");
    input.replace("\n", "");
    input.replace("\t", "");
    for (int i = 0; i < input.length(); i++) {
        char c = input.charAt(i);
        if (c < 32 && c != ' ') {
            input.remove(i, 1);
            i--;
        }
    }
    return input;
}

// ============================================================
//  MQTT SETUP
// ============================================================
void setupMQTT() {
  mqttClient.setServer(mqttBroker, mqttPort);
  mqttClient.setCallback(mqttCallback);
  // The hierarchical primary payload is intentionally larger than the
  // PubSubClient default packet buffer. Make the runtime buffer explicit.
  mqttClient.setBufferSize(2048);
  ensureMQTTConnected();
}

void ensureMQTTConnected() {
  if (!mqttClient.connected()) {
    Serial.print("[MQTT] Connecting...");
    int state = mqttClient.connect(mqttClientId);
    if (state) {
      Serial.println(" OK");
      // ---- legacy topics ----
      mqttClient.subscribe("pem/control");
      mqttClient.subscribe("pem/current");
      mqttClient.subscribe("web/control");
      mqttClient.subscribe("web/mpc/decision");
      mqttClient.subscribe("power/source/selection");
      mqttClient.subscribe("power/blending/ratio");
      mqttClient.subscribe("power/mpc/decision");
      mqttClient.subscribe("power/grid/setpoint");
      mqttClient.subscribe("web/water/set");
      mqttClient.subscribe("web/water/command");
      mqttClient.subscribe("pem/web/control");
      mqttClient.subscribe("dashboard/command");
      mqttClient.subscribe("dashboard/setpoint");
      mqttClient.publish("arduino/status", "connected");
      mqttConnected = true;
      Serial.println("[MQTT] Dashboard control topics subscribed.");
    } else {
      Serial.print(" failed, rc=");
      Serial.print(mqttClient.state());
      Serial.println(" - retry in 5s");
      mqttConnected = false;
    }
  }
}

// ============================================================
//  MQTT CALLBACK (with sanitization) – TCP forwarding removed
// ============================================================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message;
  for (int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  
  Serial.print("[MQTT] RX ");
  Serial.print(topic);
  Serial.print(": ");
  Serial.println(message);
  
  // ---- Parse dashboard JSON commands ----
  StaticJsonDocument<256> jsonCmd;
  bool isJson = false;

  if (strstr(topic, "web/") != nullptr || strstr(topic, "dashboard/") != nullptr) {
    DeserializationError err = deserializeJson(jsonCmd, message);
    if (!err) {
      isJson = true;
      if (jsonCmd.containsKey("manualProduction")) {
        float prodValue = jsonCmd["manualProduction"];
        prodValue = constrain(prodValue, 0.0f, 100.0f);
        prodRateSetpoint = prodValue;
        prodRateSetpointInt = (int)round(prodValue);
        setNumber("h0", prodRateSetpointInt);
        Serial.print(" -> Production Rate: ");
        Serial.println(prodValue);
      }
      if (jsonCmd.containsKey("prodRateSet")) {
        float prodValue = jsonCmd["prodRateSet"];
        prodValue = constrain(prodValue, 0.0f, 100.0f);
        prodRateSetpoint = prodValue;
        prodRateSetpointInt = (int)round(prodValue);
        setNumber("h0", prodRateSetpointInt);
        Serial.print("✅ prodRateSet updated: ");
        Serial.println(prodValue);
      }
      // Accept the existing hierarchical dashboard payload format.
      if (jsonCmd.containsKey("type") && String(jsonCmd["type"].as<const char*>()) == "upper_hierarchical") {
        upperHierarchicalActive = true;
        if (jsonCmd.containsKey("reset_lower") && jsonCmd["reset_lower"].as<bool>()) {
          appliedCurrent = 150.0f;
          mpcOptimalCurrent = 150.0f;
        }
        upperProductionSetpoint = constrain((float)(jsonCmd["upper_prodRateSet"] | (float)prodRateSetpoint), 0.0f, 100.0f);
        prodRateSetpoint = upperProductionSetpoint;
        prodRateSetpointInt = (int)round(upperProductionSetpoint);
        setNumber("h0", prodRateSetpointInt);
        if (jsonCmd.containsKey("controller_variant")) {
          upperControllerVariant = String(jsonCmd["controller_variant"].as<const char*>());
        }
        upperCommandTimestamp = millis();
        Serial.print("⬆️ Upper hierarchical target: ");
        Serial.print(upperProductionSetpoint);
        Serial.print("% | variant=");
        Serial.println(upperControllerVariant);
      }
    }
  }
  
  // ---- String commands (unchanged) ----
  if (!isJson && strcmp(topic, "dashboard/setpoint") == 0) {
    float prodValue = constrain(message.toFloat(), 0.0f, 100.0f);
    upperHierarchicalActive = true;
    upperProductionSetpoint = prodValue;
    prodRateSetpoint = prodValue;
    prodRateSetpointInt = (int)round(prodValue);
    upperCommandTimestamp = millis();
    setNumber("h0", prodRateSetpointInt);
    Serial.print("Dashboard setpoint: ");
    Serial.println(prodValue);
  }

  if (!isJson) {
    if (strcmp(topic, "pem/control") == 0 || strcmp(topic, "web/control") == 0) {
      if (message == "start") {
        if (systemState == STATE_WAITING || systemState == STATE_STOPPED) {
          systemState = STATE_STARTING;
          stateStartTime = millis();
          updateSystemStateOnHMI();
          Serial.println("[Command] START");
        }
      } else if (message == "stop") {
        if (systemState == STATE_RUNNING || systemState == STATE_STARTING) {
          systemState = STATE_STOPPING;
          stateStartTime = millis();
          updateSystemStateOnHMI();
          Serial.println("[Command] STOP");
        }
      }
    }
    else if (strcmp(topic, "pem/web/control") == 0) {
      if (message == "START") applyControlCommand(ACTION_START);
      else if (message == "STOP") applyControlCommand(ACTION_STOP);
      else if (message == "AUTO") applyControlCommand(ACTION_AUTO);
      else if (message == "MANUAL") applyControlCommand(ACTION_MANUAL);
      else if (message == "MPC") applyControlCommand(ACTION_MPC);
      else if (message == "ECONOMIC") applyControlCommand(ACTION_ECONOMIC);
    }
    else if (strcmp(topic, "pem/current") == 0) {
      float newCurrent = message.toFloat();
      if (newCurrent >= 50 && newCurrent <= 200) {
        appliedCurrent = newCurrent;
        Serial.print("🎯 Current set: ");
        Serial.println(newCurrent);
      }
    }
    else if (strcmp(topic, "power/source/selection") == 0) {
      powerConfig.source = sanitizeString(message);
      updatePowerRelays();
    }
    else if (strcmp(topic, "power/blending/ratio") == 0) {
      float newRatio = message.toFloat();
      if (newRatio >= 0 && newRatio <= 1) {
        powerConfig.gridRatio = newRatio;
        powerConfig.pvRatio = 1.0 - newRatio;
        updatePowerRelays();
      }
    }
    else if (strcmp(topic, "web/mpc/decision") == 0 || 
             strcmp(topic, "power/mpc/decision") == 0) {
      StaticJsonDocument<256> doc;
      DeserializationError err = deserializeJson(doc, message);
      if (!err) {
        if (doc.containsKey("grid_ratio")) {
          powerConfig.gridRatio = doc["grid_ratio"];
          powerConfig.pvRatio = 1.0 - powerConfig.gridRatio;
          updatePowerRelays();
        }
        if (doc.containsKey("optimal_current")) {
          appliedCurrent = doc["optimal_current"];
        }
      }
    }
    else if (strcmp(topic, "web/water/set") == 0) {
      float newL = message.toFloat();
      if (newL >= 0) {
        water_tank = newL;
        water_alert_published = false;
        digitalWrite(BUZZER_PIN, LOW);
      }
    }
    else if (strcmp(topic, "web/water/command") == 0) {
      if (message == "refill") {
        water_tank = water_tank_initial;
        water_alert_published = false;
        digitalWrite(BUZZER_PIN, LOW);
      } else if (message == "reset_alerts") {
        water_alert_published = false;
        digitalWrite(BUZZER_PIN, LOW);
      }
    }
  }
  
  // ---- Emergency & leak / power alarms ----
  if (strcmp(topic, "pem/emergency") == 0 || strstr(topic, "emergency") != nullptr) {
    StaticJsonDocument<512> doc;
    if (!deserializeJson(doc, message)) {
      const char* reason = doc["reason"] | "UNKNOWN";
      triggerEmergencyShutdown(reason);
      if (mqttClient.connected()) {
        mqttClient.publish("arduino/emergency/ack", "{\"type\":\"emergency_ack\"}");
      }
    }
  }
  if (strstr(topic, "gas_leak") != nullptr) {
    StaticJsonDocument<512> doc;
    if (!deserializeJson(doc, message)) {
      const char* severity = doc["severity"] | "unknown";
      digitalWrite(BUZZER_PIN, HIGH);
      if (strcmp(severity, "critical") == 0) {
        triggerEmergencyShutdown("GAS_LEAK_CRITICAL");
      }
      if (mqttClient.connected()) {
        mqttClient.publish("arduino/emergency/ack", "{\"type\":\"gas_leak_ack\"}");
      }
    }
  }
  if (strstr(topic, "power_outage") != nullptr || strstr(topic, "power_alarm") != nullptr) {
    StaticJsonDocument<512> doc;
    if (!deserializeJson(doc, message)) {
      bool gridFailure = doc["grid_failure"] | true;
      triggerEmergencyShutdown(gridFailure ? "TOTAL_POWER_OUTAGE" : "GRID_POWER_FAILURE");
      if (mqttClient.connected()) {
        mqttClient.publish("arduino/emergency/ack", "{\"type\":\"power_outage_ack\"}");
      }
    }
  }
}

// ============================================================
//  LOCAL PEM PLANT MODEL
// ============================================================
static inline float hil_clipf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

float hil_o2Lpm(float J, float T_C, float deg) {
  float A_m2 = hilDesign.A_cell_cm2 / 10000.0f;
  float I    = J * A_m2;
  float health = 1.0f - 0.35f * deg;
  if (health < 0.80f) health = 0.80f;
  return (float)hilDesign.N_cells * I / (4.0f * 96485.0f) * 0.032f
         * 1000.0f / 1.429f * 60.0f * health;
}

float hil_powerKW(float J, float T_C, float deg) {
  float T_K    = T_C + 273.15f;
  float J_Acm2 = J / 10000.0f;
  float R_eff  = 0.169475f * (1.0f + deg);
  float j0_eff = 0.05428292f * (0.5f < (1.0f - 0.30f * deg) ? (1.0f - 0.30f * deg) : 0.5f);
  float kc_eff = 4e-6f * (1.0f + 0.50f * deg);
  float E_rev  = 1.42f - 0.0009f * (T_C - 75.0f) + 0.0009f * 0.10f * deg;
  float eta    = (8.314f * T_K / (0.448938f * 2.0f * 96485.0f))
                 * asinhf(J_Acm2 / (2.0f * j0_eff));
  float V      = E_rev + eta + R_eff * J_Acm2 + kc_eff * J_Acm2 * J_Acm2;
  float I      = J * hilDesign.A_cell_cm2 / 10000.0f;
  return (float)hilDesign.N_cells * V * I / 1000.0f;
}

float hil_applySafety(float J) {
  if (hilSensors.T_C > 78.0f) J = J < 12000.0f ? J : 12000.0f;
  if (hilSensors.V_cell > 2.30f) J = J < 14000.0f ? J : 14000.0f;
  return hil_clipf(J, hilDesign.Jmin_Apm2, hilDesign.Jmax_Apm2);
}

// ============================================================
//  Publish simulator state to MQTT dashboards
// ============================================================
void hilPublishSensors() {
  if (!mqttClient.connected()) return;

  StaticJsonDocument<2048> s;
  s["step"]         = hil_step_no;
  s["V_cell"]       = hilSensors.V_cell;
  s["I_stack"]      = hilSensors.I_stack;
  s["P_kW"]         = hilSensors.P_kW;
  s["O2_Lpm"]       = hilSensors.O2_Lpm;
  s["H2_kg_s"]      = hilSensors.H2_kg_s;
  s["eff_pct"]      = hilSensors.eff_pct;
  s["T_C"]          = hilSensors.T_C;
  s["storage_L"]    = hilSensors.storage_L;
  s["storage_max_L"] = hilDesign.storage_max_L;
  s["health_pct"]   = hilSensors.health_pct;
  s["J_applied"]    = hil_last_J;
  s["timestamp_ms"] = millis();
  s["water_temp_C"]      = waterTempSensor;
  s["h2_temp_C"]         = h2TempSensor;
  s["o2_temp_C"]         = o2TempSensor;
  s["cell_stack_temp_C"] = cellStackTemp;
  s["heater_temp_C"]     = heaterTempSensor;
  s["heater_temp_sensor2_C"] = heaterTempSensor2;
  s["stack_press_cable"] = stackPressureCable;
  s["water_inlet_press"] = waterInletPressure;
  s["stack_press_sensor"]= stackPressureSensor;
  s["water_conductivity"]= waterConductivity;
  s["water_level"]       = waterLevelSensor;
  s["water_flow"]        = waterFlow;
  s["mq8_h2_stack"]      = mq8H2Sensor;
  s["mq8_h2_stor"]       = mq8H2Sensor * 0.9f;
  s["o2_sensor_stack"]   = o2SensorStack;
  s["o2_sensor_stor"]    = o2SensorStorage;
  s["water_tank_L"]      = water_tank;
  s["prodRateSet"]        = prodRateSetpoint;
  s["state"]              = systemState == STATE_RUNNING ? "RUNNING" :
                             systemState == STATE_STARTING ? "STARTING" :
                             systemState == STATE_STOPPING ? "STOPPING" :
                             systemState == STATE_STOPPED ? "STOPPED" : "WAITING";
  s["mode"]               = systemMode == MODE_AUTO ? "AUTO" :
                             systemMode == MODE_MANUAL ? "MANUAL" :
                             systemMode == MODE_MPC ? "MPC" :
                             systemMode == MODE_ECONOMIC ? "ECONOMIC" : "NONE";
  s["wifi_ok"]             = wifiOK;
  s["gsm_connected"]       = gsmConnected;
  s["mqtt_connected"]      = mqttClient.connected();
  s["link_status"]         = getLinkStatus();

  char b[2048];
  size_t n = serializeJson(s, b);
  if (n > 0) mqttClient.publish(T_SIM_STATE, b);
}
// ============================================================
//  LOCAL PEM SIMULATION STEP
// ============================================================
void hil_runStep() {
  hil_step_no++;
  const bool running = systemState == STATE_RUNNING;
  const float dt = SIM_STEP_MS / 1000.0f;
  const float setpoint = constrain(prodRateSetpoint, 0.0f, 100.0f) / 100.0f;
  const float area_m2 = hilDesign.A_cell_cm2 / 10000.0f;
  float targetJ = hilDesign.Jmin_Apm2 +
                  setpoint * (hilDesign.Jmax_Apm2 - hilDesign.Jmin_Apm2);
  if (systemMode == MODE_MANUAL) {
    manualCurrentSetpoint = MIN_CURRENT + setpoint * (MAX_CURRENT - MIN_CURRENT);
    targetJ = manualCurrentSetpoint / max(0.000001f, area_m2);
    targetJ = constrain(targetJ, hilDesign.Jmin_Apm2, hilDesign.Jmax_Apm2);
  }
  hil_last_J = running ? hil_applySafety(targetJ) : 0.0f;

  const float current = running ? hil_last_J * area_m2 : 0.0f;
  const float temperatureTarget = running ? 58.0f + 0.025f * current : 25.0f;
  hilSensors.T_C += (temperatureTarget - hilSensors.T_C) * 0.08f;
  hilSensors.I_stack = current;
    const float degradation = 1.0f - hilSensors.health_pct / 100.0f;
    hilSensors.P_kW = running ? hil_powerKW(hil_last_J, hilSensors.T_C, degradation) : 0.0f;
    hilSensors.V_cell = running && current > 0.0f
      ? hilSensors.P_kW * 1000.0f / (hilDesign.N_cells * current)
      : 1.48f;
  hilSensors.O2_Lpm = running
      ? hil_o2Lpm(hil_last_J, hilSensors.T_C, 1.0f - hilSensors.health_pct / 100.0f)
      : 0.0f;
  hilSensors.H2_kg_s = running
      ? hilDesign.N_cells * current / (2.0f * 96485.0f) * 0.002016f
      : 0.0f;
  hilSensors.eff_pct = running
      ? constrain(100.0f * 1.48f * hilDesign.N_cells * current /
                  max(1.0f, hilSensors.P_kW * 1000.0f), 0.0f, 100.0f)
      : 0.0f;
  if (running) {
    hilSensors.health_pct = max(95.0f, hilSensors.health_pct - 0.000001f * dt);
    hil_storage_L += (hilSensors.O2_Lpm - hilDesign.demand_Lpm) * dt / 60.0f;
    water_tank = max(0.0f, water_tank - hilSensors.H2_kg_s * 9.0f * dt);
  }
  hil_storage_L = constrain(hil_storage_L, 0.0f, hilDesign.storage_max_L);
  hilSensors.storage_L = hil_storage_L;
  cellTemperature = hilSensors.T_C;
  cellStackTemp = hilSensors.T_C;
  stackCurrent = current;
  stackVoltage = hilSensors.V_cell * 20.0f;
  h2ProductionRate = hilSensors.H2_kg_s;
  o2ProductionRate = hilSensors.O2_Lpm / 3.6f;
  smoothEfficiency = hilSensors.eff_pct;
  o2Purity = constrain(99.0f + hilSensors.health_pct * 0.01f, 95.0f, 100.0f);
  waterLevelSensor = water_tank;
  appliedCurrent = current;
}

// ============================================================
//  MQTT DATA PUBLISHING (unchanged)
// ============================================================
void sendStatusHeartbeat() {
  if (!mqttClient.connected()) return;
  StaticJsonDocument<256> status;
  status["device_id"] = "arduino_pem_giga_001";
  status["status"] = "connected";
  status["uptime_ms"] = millis();
  status["wifi_ok"] = wifiOK;
  status["gsm_ok"] = gsmOK;
  status["gsm_connected"] = gsmConnected;
  status["mqtt_connected"] = mqttClient.connected();
  status["link_status"] = getLinkStatus();
  status["simulation"] = true;
  status["simulation_step"] = hil_step_no;
  DateTime now = rtc.now();
  char dateStr[64];
  snprintf(dateStr, sizeof(dateStr), "%02d-%02d-%04d %02d:%02d:%02d",
           now.day(), now.month(), now.year(), now.hour(), now.minute(), now.second());
  status["rtcDateTime"] = dateStr;
  char buffer[384];
  serializeJson(status, buffer);
  bool pub = mqttClient.publish("arduino/status", buffer);
  if (pub) {
    Serial.println("💚 Status heartbeat sent");
  } else {
    Serial.println("❌ Status heartbeat failed");
  }
}

float safeFloat(float value) {
  if (isnan(value) || isinf(value)) return 0.0f;
  return value;
}

void updateEfficiencyValue() {
  smoothEfficiency = hilSensors.eff_pct;
}

void sendMQTTData() {
  if (wifiOK && mqttClient.connected()) {
    if (!mqttClient.connected()) {
      ensureMQTTConnected();
      return;
    }
    float safeProduction = constrain(prodRateSetpoint, 0.0f, 100.0f);
    int safeSlider = constrain((int)round(prodRateSetpoint), 0, 100);

    bool pub1 = false;
    bool pub2 = false;
    bool pub3 = false;

    // ---- Part 1 ----
    StaticJsonDocument<512> doc1;
    doc1["prodRateSet"] = safeProduction;
    doc1["efficiency"] = smoothEfficiency;
    doc1["health"] = hilSensors.health_pct;
    doc1["temperature"] = cellTemperature;
    doc1["voltage"] = stackVoltage;
    doc1["current"] = stackCurrent;
    doc1["o2Purity"] = o2Purity;
    doc1["water_tank_l"] = water_tank;
    doc1["O2_Lpm"] = hilSensors.O2_Lpm;
    doc1["H2_kg_s"] = hilSensors.H2_kg_s;
    doc1["P_kW"] = hilSensors.P_kW;
    doc1["storage_L"] = hilSensors.storage_L;
    doc1["state"] = systemState == STATE_RUNNING ? "RUNNING" : "STOPPED";
    doc1["mode"] = systemMode == MODE_AUTO ? "AUTO" : systemMode == MODE_MANUAL ? "MANUAL" : systemMode == MODE_MPC ? "MPC" : "NONE";
    char buf1[512];
    size_t len1 = serializeJson(doc1, buf1);
    pub1 = (len1 > 0 && len1 < sizeof(buf1)) && mqttClient.publish("arduino/sensors/primary", buf1);

    // ---- Part 2 ----
    StaticJsonDocument<1536> doc2;
    doc2["waterTempSensor"] = waterTempSensor;
    doc2["h2TempSensor"] = h2TempSensor;
    doc2["o2TempSensor"] = o2TempSensor;
    doc2["cellStackTemp"] = cellStackTemp;
    doc2["heaterTempSensor"] = heaterTempSensor;
    doc2["stackPressureCable"] = stackPressureCable;
    doc2["waterInletPressure"] = waterInletPressure;
    doc2["stackPressureSensor"] = stackPressureSensor;
    char buf2[1024];
    size_t len2 = serializeJson(doc2, buf2);
    if (len2 == 0 || len2 >= sizeof(buf2)) {
        Serial.println("⚠️ P2 serialization error (buffer overflow or empty)");
    } else {
        buf2[len2] = '\0';
        pub2 = (len2 > 0 && len2 < sizeof(buf2)) && mqttClient.publish("arduino/sensors/secondary", buf2);
        if (!pub2) {
            Serial.print("⚠️ P2 FAILED! Payload: ");
            Serial.println(buf2);
        }
    }

    // ---- Part 3 ----
    StaticJsonDocument<1024> doc3;
    doc3["waterConductivity"] = waterConductivity;
    doc3["waterLevelSensor"] = waterLevelSensor;
    doc3["waterFlow"] = waterFlow;
    doc3["mq8H2Sensor"] = mq8H2Sensor;
    doc3["o2SensorStack"] = o2SensorStack;
    doc3["o2SensorStorage"] = o2SensorStorage;
    char buf3[1024];
    size_t len3 = serializeJson(doc3, buf3);
    if (len3 == 0 || len3 >= sizeof(buf3)) {
        Serial.println("⚠️ P3 serialization error (buffer overflow or empty)");
    } else {
        buf3[len3] = '\0';
        pub3 = (len3 > 0 && len3 < sizeof(buf3)) && mqttClient.publish("arduino/sensors/tertiary", buf3);
        if (!pub3) {
            Serial.print("⚠️ P3 FAILED! Payload: ");
            Serial.println(buf3);
        }
    }

    Serial.print("📤 P1 len=");
    Serial.print(len1);
    Serial.print(pub1 ? " ✅ " : " ❌ ");
    Serial.print("P2 len=");
    Serial.print(len2);
    Serial.print(pub2 ? " ✅ " : " ❌ ");
    Serial.print("P3 len=");
    Serial.print(len3);
    Serial.print(pub3 ? " ✅ " : " ❌ ");
    Serial.print(" ");
    Serial.print(" | State=");
    Serial.println(mqttClient.state());
  }
  else if (!wifiOK && gsmConnected) {
    sendDataViaGSMHTTP();
  }
}

// ============================================================
//  POWER RELAYS (unchanged)
// ============================================================
void updatePowerRelays() {
  if (powerConfig.gridRatio > 0.1 && powerConfig.gridAvailable) {
    digitalWrite(GRID_RELAY, HIGH);
  } else {
    digitalWrite(GRID_RELAY, LOW);
  }
  if (powerConfig.pvRatio > 0.1 && powerConfig.pvAvailable) {
    digitalWrite(PV_RELAY, HIGH);
  } else {
    digitalWrite(PV_RELAY, LOW);
  }
}

// ============================================================
//  NEXTION HMI (unchanged)
// ============================================================
void sendToNextion(const char *fmt, ...) {
  if (!nextionActive) return;
  char buf[300];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  nexSerial.print(buf);
  nexSerial.write(0xFF);
  nexSerial.write(0xFF);
  nexSerial.write(0xFF);
}

void setText(const char *component, const char *txt) {
  char buf[340];
  snprintf(buf, sizeof(buf), "%s.txt=\"%s\"", component, txt);
  sendToNextion("%s", buf);
}
void setText(const char *component, String s) { setText(component, s.c_str()); }

void setNumber(const char *component, int val) {
  if (strcmp(component, "h0") == 0 && currentPage != PAGE_0) return;
  char buf[100];
  snprintf(buf, sizeof(buf), "%s.val=%d", component, val);
  sendToNextion("%s", buf);
}

void switchToPage(NextionPage page) {
  if (!nextionActive) return;
  if (page == currentPage) return;            // no-op if same page
  char cmd[20];
  snprintf(cmd, sizeof(cmd), "page %d", page);
  sendToNextion(cmd);
  currentPage = page;
  // Light refresh — just re-sync current values, don't wipe everything
  switch(page) {
    case PAGE_0: updatePage0Content(); break;
    case PAGE_1: updatePage1Content(); break;
    case PAGE_2: updatePage2Content(); break;
  }
}

void updatePage0Content() {
  if (!nextionActive) return;
  DateTime dt = rtc.now();
  char buf[32];
  snprintf(buf, sizeof(buf), "%02d", dt.hour()); setText("t0", buf);
  snprintf(buf, sizeof(buf), "%02d", dt.minute()); setText("t1", buf);
  snprintf(buf, sizeof(buf), "%02d", dt.second()); setText("t2", buf);
  char dateStr[32];
  snprintf(dateStr, sizeof(dateStr), "%02d %s %04d", dt.day(),
           (const char*[]){"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"}[dt.month()-1],
           dt.year());
  setText("t3", dateStr);
  char upd[16];
  snprintf(upd, sizeof(upd), "%02d:%02d:%02d", dt.hour(), dt.minute(), dt.second());
  setText("t8", upd);
  setNumber("h0", prodRateSetpointInt);
  updateEfficiencyOnHMI();
  updateBatteryOnHMI();
  updateSystemStateOnHMI();
}

void updatePage1Content() {
  if (!nextionActive) return;
  char tempBuffer[20];
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f°C", waterTempSensor); setText("t0", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f°C", h2TempSensor); setText("t1", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f°C", o2TempSensor); setText("t2", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f°C", cellStackTemp); setText("t3", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f°C", heaterTempSensor); setText("t4", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.2f bar", stackPressureCable); setText("t5", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.2f bar", waterInletPressure); setText("t6", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.2f bar", stackPressureSensor); setText("t7", tempBuffer);
  setNumber("j0", (int)map((long)(waterTempSensor * 10), 200, 300, 0, 100));
  setNumber("j1", (int)map((long)(h2TempSensor * 10), 250, 350, 0, 100));
  setNumber("j2", (int)map((long)(o2TempSensor * 10), 200, 300, 0, 100));
  setNumber("j3", (int)map((long)(cellStackTemp * 10), 600, 800, 0, 100));
  setNumber("j4", (int)map((long)(heaterTempSensor * 10), 350, 600, 0, 100));
  setNumber("j5", (int)map((long)(stackPressureCable * 100), 150, 400, 0, 100));
  setNumber("j6", (int)map((long)(waterInletPressure * 100), 200, 500, 0, 100));
  setNumber("j7", (int)map((long)(stackPressureSensor * 100), 200, 450, 0, 100));
  page1Initialized = true;
}

void updatePage2Content() {
  if (!nextionActive) return;
  char tempBuffer[20];
  snprintf(tempBuffer, sizeof(tempBuffer), "%.2f µS/cm", waterConductivity); setText("t0", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f%%", waterLevelSensor); setText("t1", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.2f L/min", waterFlow); setText("t2", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f ppm", mq8H2Sensor); setText("t3", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f°C", heaterTempSensor2); setText("t4", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f%%", o2SensorStack); setText("t5", tempBuffer);
  snprintf(tempBuffer, sizeof(tempBuffer), "%.1f%%", o2SensorStorage); setText("t6", tempBuffer);
  setNumber("j0", (int)map((long)(waterConductivity * 100), 10, 200, 0, 100));
  setNumber("j1", (int)waterLevelSensor);
  setNumber("j2", (int)map((long)(waterFlow * 100), 50, 500, 0, 100));
  setNumber("j3", (int)map((long)(mq8H2Sensor * 10), 100, 2000, 0, 100));
  setNumber("j4", (int)map((long)(heaterTempSensor2 * 10), 350, 600, 0, 100));
  setNumber("j5", (int)o2SensorStack);
  setNumber("j6", (int)o2SensorStorage);
  page2Initialized = true;
}

void initNextionDisplay() {
  Serial.println("[Nextion] Waiting for display boot...");
  nexSerial.begin(9600);
  nextionInitPending = true;
  nextionInitialized = false;
  nextionActive = false;
  lastNextionInit = millis();
}

void initializeNextionAfterBoot() {
  Serial.println("[Nextion] Initializing display...");
  nextionActive = true;
  nextionInitialized = true;
  nextionInitPending = false;
  currentPage = PAGE_0;
  nexSerial.print("bkcmd=0");
  nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
  nexSerial.print("sleep=0");
  nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
  nexSerial.print("dim=100");
  nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
  nexSerial.print("page 0");
  nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
  updatePage0Content();
  setNumber("h0", prodRateSetpointInt);
}

void nextionHeartbeat() {
  if (nextionInitPending) {
    if (millis() - lastNextionInit < NEXTION_BOOT_SETTLE_MS) return;
    initializeNextionAfterBoot();
    return;
  }
  if (!nextionActive) {
    if (!nextionInitialized && millis() - lastNextionInit >= NEXTION_INIT_RETRY_MS) {
      lastNextionInit = millis();
      initNextionDisplay();
    }
    return;
  }
  nexSerial.print("sendme");
  nexSerial.write(0xFF); nexSerial.write(0xFF); nexSerial.write(0xFF);
}

void updateSliderOnHMI() {
  if (!nextionActive || currentPage != PAGE_0) return;
  static int lastSliderValue = -1;
  if (prodRateSetpointInt != lastSliderValue) {
    setNumber("h0", prodRateSetpointInt);
    lastSliderValue = prodRateSetpointInt;
  }
}

// ============================================================
//  BATTERY (unchanged)
// ============================================================
float readBatteryVoltage() {
  float raw = (float)analogRead(BAT_PIN) / ((1 << ADC_BITS) - 1) * ADC_REF_VOLTAGE;
  return raw * VOLTAGE_DIVIDER_FACTOR;
}
float smoothBatteryVoltage() {
  static float lastBatt = 3.8f;
  float newV = readBatteryVoltage();
  lastBatt = 0.9f * lastBatt + 0.1f * newV;
  return lastBatt;
}
int batteryPercentFromVoltage(float v) {
  float pct = (v - 0.3f) / (0.44f - 0.3f) * 100.0f;
  return constrain((int)round(pct), 0, 100);
}
void updateBatteryOnHMI() {
  float v = smoothBatteryVoltage();
  int pct = batteryPercentFromVoltage(v);
  setNumber("j8", pct);
}

// ============================================================
//  SENSORS (unchanged)
// ============================================================
float readCellTemperature() {
  DateTime now = rtc.now();
  if (now.year() >= 2024 && now.year() <= 2099) {
    float rtcTemp = rtc.getTemperature();
    rtcTemp += (random(-20, 20) / 10.0f);
    return rtcTemp;
  } else {
    return 25.0f + (random(-50, 50) / 10.0f);
  }
}
float readStackVoltage() {
  float v = 38.0f + (random(-20, 20) / 10.0f);
  return constrain(v, 35.0f, 42.0f);
}
float readStackCurrent() {
  return appliedCurrent + (random(-10, 10) / 10.0f);
}
float readO2Purity() {
  float p = 99.5f + (random(-5, 5) / 10.0f);
  return constrain(p, 95.0f, 100.0f);
}
void readAllSensors() {
  cellTemperature = readCellTemperature();
  stackVoltage = readStackVoltage();
  stackCurrent = readStackCurrent();
  o2Purity = readO2Purity();
  h2ProductionRate = appliedCurrent * 0.00042f;
  o2ProductionRate = appliedCurrent * 0.00021f;
}
void updatePage1Sensors() {
  waterTempSensor += (random(-30, 30) / 100.0f); waterTempSensor = constrain(waterTempSensor, 20.0f, 30.0f);
  h2TempSensor += (random(-40, 40) / 100.0f); h2TempSensor = constrain(h2TempSensor, 25.0f, 35.0f);
  o2TempSensor += (random(-30, 30) / 100.0f); o2TempSensor = constrain(o2TempSensor, 20.0f, 30.0f);
  cellStackTemp += (random(-50, 50) / 100.0f); cellStackTemp = constrain(cellStackTemp, 60.0f, 80.0f);
  heaterTempSensor += (random(-60, 60) / 100.0f); heaterTempSensor = constrain(heaterTempSensor, 35.0f, 60.0f);
  stackPressureCable += (random(-30, 30) / 100.0f); stackPressureCable = constrain(stackPressureCable, 1.5f, 4.0f);
  waterInletPressure += (random(-40, 40) / 100.0f); waterInletPressure = constrain(waterInletPressure, 2.0f, 5.0f);
  stackPressureSensor += (random(-35, 35) / 100.0f); stackPressureSensor = constrain(stackPressureSensor, 2.0f, 4.5f);
}
void updatePage2Sensors() {
  waterConductivity += (random(-10, 10) / 1000.0f); waterConductivity = constrain(waterConductivity, 0.1f, 2.0f);
  waterLevelSensor = water_tank + (random(-20, 20) / 10.0f); waterLevelSensor = constrain(waterLevelSensor, 0.0f, 100.0f);
  waterFlow = appliedCurrent / 40.0f + (random(-20, 20) / 10.0f); waterFlow = constrain(waterFlow, 0.5f, 5.0f);
  mq8H2Sensor = h2ProductionRate * 200.0f + (random(-30, 30) / 10.0f); mq8H2Sensor = constrain(mq8H2Sensor, 10.0f, 200.0f);
  heaterTempSensor2 += (random(-60, 60) / 100.0f); heaterTempSensor2 = constrain(heaterTempSensor2, 35.0f, 60.0f);
  o2SensorStack = o2Purity - 5.0f + (random(-20, 20) / 10.0f); o2SensorStack = constrain(o2SensorStack, 70.0f, 95.0f);
  o2SensorStorage = o2Purity - 2.0f + (random(-20, 20) / 10.0f); o2SensorStorage = constrain(o2SensorStorage, 80.0f, 98.0f);
}

// ============================================================
//  GSM (simplified, unchanged)
// ============================================================
void updateGsmSignal() {
  for (int i=4;i<=7;++i) {
    setNumber(String("j" + String(i)).c_str(), 0);
    sendToNextion("j%d.bco=65504", i);
  }
  gsmOK = false;
}
String sendATCommand(const char *cmd, unsigned long timeout=1000) {
  simSerial.print(cmd);
  unsigned long start = millis();
  String response = "";
  while (millis() - start < timeout) {
    while (simSerial.available()) response += (char)simSerial.read();
  }
  return response;
}
bool initializeGSMModem() {
  if (gsmInitialized) return true;
  Serial.println("[GSM] Init...");
  delay(500);
  String resp = sendATCommand("AT\r\n", 1000);
  if (resp.indexOf("OK") < 0) return false;
  resp = sendATCommand("AT+CPIN?\r\n", 1000);
  if (resp.indexOf("READY") < 0) return false;
  gsmInitialized = true;
  return true;
}
bool connectGPRS() {
  if (!initializeGSMModem()) return false;
  Serial.println("[GSM] Connecting GPRS...");
  String resp = sendATCommand("AT+CSTT=\"safaricom\"\r\n", 2000);
  if (resp.indexOf("OK") < 0) return false;
  resp = sendATCommand("AT+CIICR\r\n", 3000);
  if (resp.indexOf("OK") < 0) return false;
  resp = sendATCommand("AT+CIFSR\r\n", 2000);
  if (resp.indexOf(".") > 0) {
    gsmConnected = true;
    return true;
  }
  return false;
}
void ensureGSMConnected() {
  if (!gsmConnected && !wifiOK) connectGPRS();
}
void checkGSMStatus() { /* placeholder */ }
void ensureConnectivity() {
  ensureWiFiConnected();
  if (!wifiOK && !gsmConnected) ensureGSMConnected();
  if (wifiOK) usingGSM = false;
  else if (gsmConnected) usingGSM = true;
  if (wifiOK && !mqttClient.connected()) ensureMQTTConnected();
}
void sendDataViaGSMHTTP() {
  // not used
}

// ============================================================
//  WIFI (unchanged)
// ============================================================
void ensureWiFiConnected() {
  if(WiFi.status() != WL_CONNECTED) {
    WiFi.begin(ssid, password);
    unsigned long start = millis();
    while(WiFi.status() != WL_CONNECTED && millis() - start < 4000) delay(200);
  }
  wifiOK = (WiFi.status() == WL_CONNECTED);
}
void updateWiFiVisual() {
  if(!wifiOK){
    for(int i=0;i<=4;i++) sendToNextion("vis p%d,0", i);
    sendToNextion("vis p0,1");
    return;
  }
  long rssi = WiFi.RSSI();
  int level;
  if (rssi > -50) level = 4;
  else if (rssi > -60) level = 3;
  else if (rssi > -70) level = 2;
  else if (rssi > -80) level = 1;
  else level = 0;
  for(int i=0;i<=4;i++) sendToNextion("vis p%d,%d", i, (i<=level)?1:0);
}

// ============================================================
//  EFFICIENCY GAUGE
// ============================================================
void updateEfficiencyOnHMI() {
  if (!nextionActive) return;
  const float eff = hilSensors.eff_pct;
  int effInt = (int)round(eff);
  effInt = constrain(effInt, 0, 100);
  const int mapLen = sizeof(gaugeMap) - 1;
  int idx = (int)round((float)effInt * (mapLen - 1) / 100.0f);
  idx = constrain(idx, 0, mapLen - 1);
  char gaugeChar[2] = {gaugeMap[idx], 0};
  setText("t6", effInt == 0 ? " " : gaugeChar);
  setText("t9", String(effInt) + "%");
}

// ============================================================
//  SYSTEM STATE ON HMI
// ============================================================
void updateSystemStateOnHMI() {
  if (!nextionActive || currentPage != PAGE_0) return;
  const String linkStatus = getLinkStatus();

  String status;
  switch(systemState){
    case STATE_WAITING: status="WAITING "; break;
    case STATE_STARTING: status="STARTING "; break;
    case STATE_RUNNING:
      status = "RUNNING "; break;
    case STATE_STOPPING: status="STOPPING "; break;
    case STATE_STOPPED: status="STOPPED "; break;
  }
  if (systemState == STATE_WAITING || systemState == STATE_STARTING ||
      systemState == STATE_RUNNING) {
    switch (systemMode) {
      case MODE_AUTO: status += "AUTO "; break;
      case MODE_MANUAL: status += "MANUAL "; break;
      case MODE_MPC: status += "MPC "; break;
      case MODE_ECONOMIC: status += "ECO "; break;
      default: break;
    }
  }
  status += linkStatus;
  setText("t7", status);
  String powerText = powerConfig.source + " G:" + String(int(powerConfig.gridRatio*100))
                     + "% P:" + String(int(powerConfig.pvRatio*100)) + "%";
  setText("t12", powerText);

  float o2_display = constrain(hilSensors.O2_Lpm / 3.6f, 0.0f, 100.0f);
  float h2_display = constrain(hilSensors.H2_kg_s * 500.0f, 0.0f, 100.0f);
  setNumber("j3", (int)round(h2_display));
  setNumber("j2", (int)round(o2_display));
  setNumber("j1", (int)round(cellTemperature));
  char tempText[10];
  snprintf(tempText, sizeof(tempText), "%.1fC", cellTemperature);
  setText("t4", tempText);
  setNumber("j0", (int)round(water_tank));
}

const char* getLinkStatus() {
  if (wifiOK && mqttClient.connected()) return "WIFI GOOD";
  if (wifiOK) return "WIFI BAD";
  if (gsmConnected) return "GSM NO MQTT";
  return "OFFLINE BAD";
}

// ============================================================
//  MPC (classic path, unchanged)
// ============================================================
float runIndustrialMPC() {
    if((systemMode != MODE_MPC && systemMode != MODE_ECONOMIC) && !upperHierarchicalActive) return appliedCurrent;

    float productionReference = (upperHierarchicalActive ? upperProductionSetpoint : prodRateSetpoint) / 100.0f
                                * LOWER_H2_PRODUCTION_AT_MAX_CURRENT;

    industrialMPC.setReference(productionReference);
    float currentState = h2ProductionRate;
    float optimalControl = industrialMPC.computeControl(currentState, appliedCurrent, powerConfig);
    mpcOptimalCurrent = optimalControl;
    return optimalControl;
}

// ============================================================
//  LOWER-LAYER OUTPUT FOR DASHBOARD TELEMETRY
// ============================================================
void publishLowerControl() {
  if (!mqttConnected || !mqttClient.connected() || !upperHierarchicalActive) return;

  float lowerPct = 0.0f;
  if (appliedCurrent > 0.0f) {
    lowerPct = (appliedCurrent - MIN_CURRENT) / max(1.0f, (MAX_CURRENT - MIN_CURRENT)) * 100.0f;
  }
  lowerPct = constrain(lowerPct, 0.0f, 100.0f);

  StaticJsonDocument<384> doc;
  doc["type"] = "lower_control";
  doc["active"] = (systemState == STATE_RUNNING || systemState == STATE_STARTING);
  doc["upper_target_pct"] = upperProductionSetpoint;
  doc["lower_control_pct"] = lowerPct;
  doc["applied_current_A"] = appliedCurrent;
  doc["mpc_optimal_current_A"] = mpcOptimalCurrent;
  doc["controller_variant"] = upperControllerVariant;
  doc["timestamp_ms"] = millis();
  char buffer[384];
  serializeJson(doc, buffer);
  mqttClient.publish("arduino/lower_control", buffer);
}

// ============================================================
//  SAFETY (unchanged)
// ============================================================
void enforceSafetyConstraints() {
  float safeCurrent = appliedCurrent;
  if (cellTemperature > 75.0f) safeCurrent = min(safeCurrent, 150.0f);
  if (cellTemperature > MAX_TEMPERATURE - 2.0f) safeCurrent = min(safeCurrent, 120.0f);
  if (stackVoltage > MAX_VOLTAGE - 2.0f) safeCurrent = min(safeCurrent, 160.0f);
  if (o2Purity < MIN_O2_PURITY + 0.2f) safeCurrent = min(safeCurrent, 140.0f);
  safeCurrent = constrain(safeCurrent, MIN_CURRENT, MAX_CURRENT);
  if (abs(safeCurrent - appliedCurrent) > 5.0f) {
    appliedCurrent = safeCurrent;
  }
}
void performSafetyCheck() {
  if (systemState != STATE_RUNNING) {
    appliedCurrent = 0.0f;
    return;
  }
  if (currentPage == PAGE_0) setNumber("j0", (int)round(water_tank));
  if (water_tank <= water_low_threshold && !water_alert_published) {
      StaticJsonDocument<128> alert;
      alert["alert"] = "LOW_WATER";
      alert["water_l"] = water_tank;
      char abuf[128]; serializeJson(alert, abuf);
      mqttClient.publish("arduino/water/alert", abuf);
      water_alert_published = true;
      digitalWrite(BUZZER_PIN, HIGH);
      if (systemState == STATE_RUNNING) {
         systemState = STATE_STOPPING;
         stateStartTime = millis();
         updateSystemStateOnHMI();
      }
  }
  if (water_tank <= water_emergency_threshold) {
      systemState = STATE_STOPPING;
      stateStartTime = millis();
      appliedCurrent = 0.0f;
      digitalWrite(GRID_RELAY, LOW);
      digitalWrite(PV_RELAY, LOW);
      digitalWrite(BUZZER_PIN, HIGH);
  }
  if (hilSensors.T_C > MAX_TEMPERATURE || hilSensors.V_cell > 2.30f || o2Purity < MIN_O2_PURITY) {
    systemState = STATE_STOPPING;
    stateStartTime = millis();
    appliedCurrent = 0.0f;
    digitalWrite(GRID_RELAY, LOW);
    digitalWrite(PV_RELAY, LOW);
  }
}

// ============================================================
//  EMERGENCY SHUTDOWN (unchanged)
// ============================================================
void triggerEmergencyShutdown(const char* reason) {
  Serial.println("!!! EMERGENCY SHUTDOWN !!!");
  systemState = STATE_STOPPED;
  systemMode = MODE_NONE;
  mpcControlActive = false;
  appliedCurrent = 0.0f;
  digitalWrite(GRID_RELAY, LOW);
  digitalWrite(PV_RELAY, LOW);
  digitalWrite(BUZZER_PIN, HIGH);
  if (nextionActive) {
    setText("t7", "EMERGENCY");
    setText("t12", reason);
  }
  if (mqttClient.connected()) {
    StaticJsonDocument<256> emergencyStatus;
    emergencyStatus["type"] = "emergency_shutdown";
    emergencyStatus["reason"] = reason;
    emergencyStatus["timestamp"] = millis();
    emergencyStatus["system_state"] = "STOPPED";
    char buffer[256];
    serializeJson(emergencyStatus, buffer);
    mqttClient.publish("arduino/emergency/status", buffer);
  }
}

// ============================================================
//  CURRENT APPLICATION (unchanged)
// ============================================================
void applyCurrent(float current) {
  current = constrain(current, MIN_CURRENT, MAX_CURRENT);
  appliedCurrent = current;
}

// ============================================================
//  NEXTION INPUT HANDLING (unchanged)
// ============================================================
int extractFirstInt(const String &s){
  String num="";
  for(unsigned int i=0;i<s.length();++i){
    char c=s.charAt(i);
    if(isDigit(c)||(c=='-'&&num.length()==0)) num+=c;
    else if(num.length()) break;
  }
  return num.length() ? num.toInt() : 0;
}
void handleNextionInput(){
  static String buf="";
  static uint8_t ffCount=0;
  static bool awaitingPageId=false;
  static uint8_t touchState=0;
  static uint8_t touchPage=0;
  static uint8_t touchComponent=0;
  static uint8_t touchEvent=0;
  while(nexSerial.available()){
    uint8_t c=(uint8_t)nexSerial.read();
    if (touchState != 0) {
      if (touchState == 1) touchPage = c;
      else if (touchState == 2) touchComponent = c;
      else if (touchState == 3) touchEvent = c;
      else if (c != 0xFF) touchState = 0;
      if (touchState == 6) {
        handleNextionTouch(touchPage, touchComponent, touchEvent);
        touchState = 0;
      } else if (touchState != 0) {
        touchState++;
      }
      continue;
    }
    if (c == 0x65) {
      buf="";
      ffCount=0;
      touchState=1;
      continue;
    }
    if (c == 0x66) {
      buf="";
      ffCount=0;
      awaitingPageId=true;
      continue;
    }
    if (awaitingPageId) {
      awaitingPageId=false;
      if (c <= PAGE_2 && c != currentPage) {
        currentPage=(NextionPage)c;
        switch (currentPage) {
          case PAGE_0: updatePage0Content(); break;
          case PAGE_1: updatePage1Content(); break;
          case PAGE_2: updatePage2Content(); break;
        }
      }
      continue;
    }
    if(c==0xFF){
      ffCount++;
      if(ffCount>=3){
        String proc=buf; buf=""; ffCount=0; proc.trim();
        if(proc.length()==0) continue;
        if (proc.startsWith("page")) {
          int pageNum = extractFirstInt(proc);
          if (pageNum >= 0 && pageNum <= 2) switchToPage((NextionPage)pageNum);
        }
        else if (proc == "POWER" || proc == "START" || proc == "STOP" ||
                 proc == "AUTO" || proc == "MANUAL" || proc == "MPC" ||
                 proc == "ECONOMIC") {
          handleNextionTextCommand(proc);
        }
        else if (proc.startsWith("h0=") || proc.startsWith("h0.val=")) {
          int value = extractFirstInt(proc);
          value = constrain(value, 0, 100);
          if (value != prodRateSetpointInt) {
            prodRateSetpointInt = value;
            prodRateSetpoint = (float)value;
            sliderMoved = true;
            manualCurrentSetpoint = map(value, 0, 100, 100, 200);
            if(systemMode == MODE_MANUAL) applyCurrent(manualCurrentSetpoint);
            setNumber("h0", value);
            if(mqttConnected){
              StaticJsonDocument<128> j;
              j["prodRate"]=value;
              j["manualCurrent"]=manualCurrentSetpoint;
              char b[128]; serializeJson(j,b);
              mqttClient.publish("arduino/slider", b);
            }
          }
        }
        else if (proc.startsWith("b0=")) {
          handleNextionTextCommand(proc);
        }
        else if (proc.startsWith("b1=")) {
          handleNextionTextCommand(proc);
        }
        else if (proc.startsWith("b2=")) {
          handleNextionTextCommand(proc);
        }
        else if (proc.startsWith("b3=")) {
          handleNextionTextCommand(proc);
        }
        else if (proc.startsWith("b4=")) {
          applyNextionAction(NEXTION_MPC_BUTTON_ID);
        }
        else if (proc.startsWith("b5=")) {
          applyNextionAction(NEXTION_ECONOMIC_BUTTON_ID);
        }
      }
    } else {
      if (c == '\r' || c == '\n' || c == '\0') continue;
      buf += c;
      String command = buf;
      command.trim();
      command.toUpperCase();
      if (command == "POWER" || command == "START" || command == "STOP" ||
          command == "AUTO" || command == "MANUAL" || command == "MPC" ||
          command == "ECONOMIC") {
        buf = "";
        ffCount = 0;
        handleNextionTextCommand(command);
      } else if (command == "B0=1" || command == "B1=1" ||
                 command == "B2=1" || command == "B3=1") {
        buf = "";
        ffCount = 0;
        handleNextionTextCommand(command);
      }
    }
  }
}

void handleNextionTouch(uint8_t pageId, uint8_t componentId, uint8_t event) {
  Serial.print("[Nextion touch] page=");
  Serial.print(pageId);
  Serial.print(" component=");
  Serial.print(componentId);
  Serial.print(" event=");
  Serial.println(event);
  if (pageId == PAGE_0 && event == 1) applyNextionAction(componentId);
}

void handleNextionTextCommand(String command) {
  command.toUpperCase();
  Serial.print("[Nextion command] ");
  Serial.println(command);
  if (command == "POWER") applyControlCommand(ACTION_POWER);
  else if (command == "START" || command == "B0=1") applyControlCommand(ACTION_START);
  else if (command == "STOP" || command == "B1=1") applyControlCommand(ACTION_STOP);
  else if (command == "AUTO" || command == "B2=1") applyControlCommand(ACTION_AUTO);
  else if (command == "MANUAL" || command == "MAN" || command == "B3=1") applyControlCommand(ACTION_MANUAL);
  else if (command == "MPC" || command == "B4=1") applyControlCommand(ACTION_MPC);
  else if (command == "ECONOMIC" || command == "B5=1") applyControlCommand(ACTION_ECONOMIC);
}

void applyNextionAction(uint8_t componentId) {
  if (componentId == NEXTION_POWER_BUTTON_ID || componentId == NEXTION_START_BUTTON_ID)
    applyControlCommand(ACTION_POWER);
  else if (componentId == NEXTION_STOP_BUTTON_ID) applyControlCommand(ACTION_STOP);
  else if (componentId == NEXTION_AUTO_BUTTON_ID) applyControlCommand(ACTION_AUTO);
  else if (componentId == NEXTION_MANUAL_BUTTON_ID) applyControlCommand(ACTION_MANUAL);
  else if (componentId == NEXTION_MPC_BUTTON_ID) applyControlCommand(ACTION_MPC);
  else if (componentId == NEXTION_ECONOMIC_BUTTON_ID) applyControlCommand(ACTION_ECONOMIC);
  else {
    Serial.print("[Nextion] Unmapped button component ID: ");
    Serial.println(componentId);
  }
}

void applyControlCommand(NextionAction action) {
  const SystemState oldState = systemState;
  const SystemMode oldMode = systemMode;
  if (action == ACTION_POWER) {
    action = (systemState == STATE_RUNNING || systemState == STATE_STARTING)
        ? ACTION_STOP : ACTION_START;
  }
  if (action == ACTION_START) {
    if (systemState == STATE_WAITING || systemState == STATE_STOPPED) {
      if (systemMode == MODE_NONE) systemMode = MODE_AUTO;
      systemState = STATE_STARTING;
      stateStartTime = millis();
    }
  } else if (action == ACTION_STOP) {
    if (systemState == STATE_RUNNING || systemState == STATE_STARTING) {
      systemState = STATE_STOPPED;
      systemMode = MODE_NONE;
      mpcControlActive = false;
      upperHierarchicalActive = false;
      appliedCurrent = 0.0f;
      hilSensors.I_stack = 0.0f;
      hilSensors.P_kW = 0.0f;
      hilSensors.O2_Lpm = 0.0f;
      hilSensors.H2_kg_s = 0.0f;
      hilSensors.eff_pct = 0.0f;
      stackCurrent = 0.0f;
      h2ProductionRate = 0.0f;
      o2ProductionRate = 0.0f;
      digitalWrite(GRID_RELAY, LOW);
      digitalWrite(PV_RELAY, LOW);
    }
  } else if (action == ACTION_AUTO) {
    systemMode = MODE_AUTO;
    mpcControlActive = false;
  } else if (action == ACTION_MANUAL) {
    systemMode = MODE_MANUAL;
    mpcControlActive = false;
  } else if (action == ACTION_MPC) {
    systemMode = MODE_MPC;
    mpcControlActive = true;
  } else if (action == ACTION_ECONOMIC) {
    systemMode = MODE_ECONOMIC;
    mpcControlActive = true;
  }
  if (systemState != oldState || systemMode != oldMode) {
    Serial.print("[Control] Command applied; state=");
    Serial.print((int)systemState);
    Serial.print(" mode=");
    Serial.println((int)systemMode);
    updateSystemStateOnHMI();
  } else {
    Serial.println("[Control] Command recognized; no state transition needed");
  }
}

// ============================================================
//  MPC CONTROL HANDLER (classic path retained; HIL path handled separately)
// ============================================================
void handleMPCControl() {
  // The local stack model directly maps the dashboard setpoint to current.
  if (hilDesign.valid) return;

  if(upperHierarchicalActive || ((systemMode == MODE_MPC || systemMode == MODE_ECONOMIC) && mpcControlActive)) {
    float mpcCurrent = runIndustrialMPC();
    applyCurrent(mpcCurrent);
    performSafetyCheck();
    if (upperHierarchicalActive) publishLowerControl();
  } else if(systemMode == MODE_MANUAL) {
    applyCurrent(manualCurrentSetpoint);
    performSafetyCheck();
  } else if(systemMode == MODE_AUTO) {
    applyCurrent(150.0f);
    performSafetyCheck();
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(100);
  simSerial.begin(gsmBaud);

  Serial.println("\nPEMWE local simulator starting");
  pinMode(GRID_RELAY, OUTPUT);
  pinMode(PV_RELAY, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(GRID_RELAY, LOW);
  digitalWrite(PV_RELAY, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  analogReadResolution(ADC_BITS);
  randomSeed(analogRead(A0) ^ micros());

  if (!rtc.begin()) Serial.println("[RTC] RTC not found");
  else {
    DateTime nowRTC = rtc.now();
    if (nowRTC.year() < 2024 || nowRTC.year() > 2099) {
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
  }

  hilDesign.valid = true;
  hilSensors.T_C = hilDesign.T_C;
  hilSensors.storage_L = hil_storage_L;
  initNextionDisplay();
  delay(NEXTION_BOOT_SETTLE_MS);
  initializeNextionAfterBoot();

  ensureWiFiConnected();
  updateWiFiVisual();
  updateGsmSignal();
  updateBatteryOnHMI();

  setupMQTT();

  lastFullUpdate = lastMqttUpdate = lastSafetyCheck = lastMPCUpdate = lastEfficiencyUpdate =
  lastNextionHeartbeat = lastNextionInit = lastSliderUpdate = lastStatusUpdate =
  lastPage1Update = lastPage2Update = millis();

  Serial.println("PEMWE simulator ready");
}

// ============================================================
//  LOOP
// ============================================================
void loop(){
  unsigned long now = millis();

  mqttClient.loop();
  handleNextionInput();

  if (now - hil_last_step_ms >= SIM_STEP_MS) {
    hil_last_step_ms = now;
    hil_runStep();
  }
  if (now - hil_last_pub_ms >= MQTT_UPDATE_MS) {
    hil_last_pub_ms = now;
    hilPublishSensors();
  }

  if(now - lastSliderUpdate >= SLIDER_UPDATE_MS){
    lastSliderUpdate = now;
    updateSliderOnHMI();
  }
  if(now - lastNextionHeartbeat >= NEXTION_HEARTBEAT_MS){
    lastNextionHeartbeat = now;
    nextionHeartbeat();
  }
  if(now - lastMPCUpdate >= MPC_UPDATE_MS){
    lastMPCUpdate = now;
    handleMPCControl();
  }
  if(now - lastSafetyCheck >= SAFETY_CHECK_MS){
    lastSafetyCheck = now;
    performSafetyCheck();
  }
  if(now - lastFullUpdate >= FULL_UPDATE_MS){
    lastFullUpdate = now;
    if (currentPage == PAGE_0) {
      updatePage0Content();
      updateBatteryOnHMI();
      updateSystemStateOnHMI();
    }
  }
  if(now - lastEfficiencyUpdate >= EFFICIENCY_UPDATE_MS) {
    lastEfficiencyUpdate = now;
    updateEfficiencyValue();
    if (currentPage == PAGE_0) updateEfficiencyOnHMI();
  }
  if(now - lastMqttUpdate >= MQTT_UPDATE_MS){
    lastMqttUpdate = now;
    updateEfficiencyValue();
    sendMQTTData();
  }
  if(now - lastPage1Update >= PAGE1_UPDATE_MS) {
    lastPage1Update = now;
    updatePage1Sensors();
    if (currentPage == PAGE_1) updatePage1Content();
  }
  if(now - lastPage2Update >= PAGE2_UPDATE_MS) {
    lastPage2Update = now;
    updatePage2Sensors();
    if (currentPage == PAGE_2) updatePage2Content();
  }

  // State machine
  if(systemState == STATE_STARTING && now - stateStartTime >= START_DELAY){
    if(systemMode == MODE_NONE) systemMode = MODE_AUTO;
    systemState = STATE_RUNNING;
    updateSystemStateOnHMI();
  }
  else if(systemState == STATE_STOPPING && now - stateStartTime >= STOP_DELAY){
    systemState = STATE_STOPPED;
    systemMode = MODE_NONE;
    mpcControlActive = false;
    upperHierarchicalActive = false;
    upperControllerVariant = "UNKNOWN";
    appliedCurrent = 0.0f;
    digitalWrite(GRID_RELAY, LOW);
    digitalWrite(PV_RELAY, LOW);
    updateSystemStateOnHMI();
    
  }

  if(now - lastStatusUpdate >= STATUS_UPDATE_MS) {
    lastStatusUpdate = now;
    sendStatusHeartbeat();
  }
  if(now - lastGsmCheckup >= GSM_CHECKUP_MS) {
    lastGsmCheckup = now;
    ensureConnectivity();
    checkGSMStatus();
  }

  delay(100);
}