/*
  ESP32 Tank Manager — Terminal via Blynk V3 (Set adds, no replace; Delete removes)
  - Terminal input/output via Blynk Terminal widget on V3
  - Add schedules using "Set hh:mm" (append). To replace: Delete then Set.
  - Delete schedules using "Delete n"
  - Blynk:
      V0: manual pump switch (1=ON,0=OFF)
      V1: pump status indicator (1=ON,0=OFF)
      V2: water level gauge (0..100)
      V3: Terminal (input & output)
  - Relay GPIO33, LED GPIO2, Ultrasonic TRIG=26 ECHO=27
  - Scheduling, critical-low auto-start, preferences, serial debug
*/

#define BLYNK_TEMPLATE_ID "TMP.......gjn"
#define BLYNK_TEMPLATE_NAME "Watertank"
#define BLYNK_AUTH_TOKEN "wIp76..............lkj"


#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Preferences.h>
#include <time.h>

const char* ssid     = "Your_Wi-Fi-name";
const char* password = "Your_Password";

// pins & logic
const int RELAY_PIN = 33;
const bool RELAY_ACTIVE_HIGH = false;
// -----------------------------------------------------------
const int LED_PIN = 2;
const bool LED_ACTIVE_HIGH = true; // Assuming LED is standard Active HIGH
#define TRIG_PIN 26
#define ECHO_PIN 27

// timing & safety
const unsigned long MAX_RUNTIME = 5UL * 60UL * 1000UL; // 5 minutes
const unsigned long READ_INTERVAL_MS = 500UL;
const int REQUIRED_EMPTY_COUNT = 3;

// prefs
Preferences prefs;
const char* PREF_NAMESPACE = "scheduleNS";
const char* KEY_FULL_CM = "fullcm";
const char* KEY_LOW_CM  = "lowcm";
const char* KEY_AUTO    = "auto";
const char* KEY_SCHED_COUNT = "sched_count"; // number of schedules

// defaults
float TANK_FULL_CM_DEFAULT = 5.0;
float TANK_LOW_CM_DEFAULT  = 45.0;
const float CRITICAL_LOW_PERCENT = 15.0;

// limits
const int MAX_SCHEDULES = 10;

// runtime state
bool filling = false;
unsigned long fillStartMs = 0;
int lastTriggerYdayForSched[MAX_SCHEDULES];

int schedCount = 0;
int schedHour[MAX_SCHEDULES];
int schedMinute[MAX_SCHEDULES];

float tankFullCm = 0.0;
float tankLowCm  = 0.0;
bool autoStartEnabled = true;

int emptyCounter = 0;
unsigned long lastUltrasonicMs = 0;
unsigned long lastStatusMs = 0;
int lastSentLevel = -1;

// forward decls
void applyRelay(bool on);
float readUltrasonicDistance();
float getWaterLevelPercentUsingThresholds(float d);
void startFilling(const char* reason);
void stopFilling(const char* reason);
void saveSettingsToPrefs();
void loadSettingsFromPrefs();
void saveSchedulesToPrefs();
void loadSchedulesFromPrefs();
void printSchedulesToTerminal();
void printStatusToTerminal();
bool parseTimeStringTo24(const String &s, int &outH, int &outM);
void processTerminalCommand(String cmd);
bool addSchedule(int h, int m);
bool deleteScheduleIndex(int idx1based);
String format12(int hour24, int minute);
void termPrint(const String &s);
void termPrintln(const String &s);

// ---------------- Blynk handlers ----------------

// V0 switch (pump manual)
BLYNK_WRITE(V0) {
  int val = param.asInt();
  if (val == 1) startFilling("Blynk Manual");
  else stopFilling("Blynk Manual");
}

// V3 Terminal receives commands from Blynk Terminal widget
BLYNK_WRITE(V3) {
  String s = param.asStr();
  s.trim();
  if (s.length() == 0) return;
  termPrintln(String("> ") + s); // echo command to terminal
  processTerminalCommand(s);
}

// Helper to also send responses to both Serial and Blynk terminal (V3)
void termPrint(const String &s) {
  Serial.print(s);
  Blynk.virtualWrite(V3, s);
}
void termPrintln(const String &s) {
  Serial.println(s);
  Blynk.virtualWrite(V3, s + "\n");
}

// push relay & level to Blynk (V0, V1, V2)
void pushRelayStateToBlynk(float levelPercent = -1.0) {
  int v = filling ? 1 : 0;
  Blynk.virtualWrite(V0, v);
  Blynk.virtualWrite(V1, v);
  if (levelPercent >= 0.0) {
    int lvlInt = (int)round(constrain(levelPercent, 0.0, 100.0));
    if (lvlInt != lastSentLevel) {
      Blynk.virtualWrite(V2, lvlInt);
      lastSentLevel = lvlInt;
    }
  } else {
    float d = readUltrasonicDistance();
    float lvl = getWaterLevelPercentUsingThresholds(d);
    if (lvl >= 0.0) {
      int lvlInt = (int)round(constrain(lvl, 0.0, 100.0));
      if (lvlInt != lastSentLevel) {
        Blynk.virtualWrite(V2, lvlInt);
        lastSentLevel = lvlInt;
      }
    }
  }
}

// ---------- helpers & core logic ----------
void applyRelay(bool on) {
  // Logic updated based on RELAY_ACTIVE_HIGH setting
  if (RELAY_ACTIVE_HIGH) digitalWrite(RELAY_PIN, on ? HIGH : LOW);
  else digitalWrite(RELAY_PIN, on ? LOW : HIGH);
  
  // LED logic remains active high
  if (LED_ACTIVE_HIGH) digitalWrite(LED_PIN, on ? HIGH : LOW);
  else digitalWrite(LED_PIN, on ? LOW : HIGH);
}

float readUltrasonicDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout
  if (duration == 0) return -1.0;
  float distance_cm = duration * 0.034 / 2.0;
  return distance_cm;
}

float getWaterLevelPercentUsingThresholds(float d) {
  if (d < 0) return -1.0;
  if (!(tankFullCm > 0 && tankLowCm > 0 && tankFullCm < tankLowCm)) return -1.0;
  if (d <= tankFullCm) return 100.0;
  if (d >= tankLowCm) return 0.0;
  float percent = ((tankLowCm - d) / (tankLowCm - tankFullCm)) * 100.0;
  return constrain(percent, 0.0, 100.0);
}

// persistence
void saveSettingsToPrefs() {
  prefs.begin(PREF_NAMESPACE, false);
  prefs.putFloat(KEY_FULL_CM, tankFullCm);
  prefs.putFloat(KEY_LOW_CM, tankLowCm);
  prefs.putBool(KEY_AUTO, autoStartEnabled);
  prefs.end();
  saveSchedulesToPrefs();
}

void loadSettingsFromPrefs() {
  prefs.begin(PREF_NAMESPACE, true);
  tankFullCm = prefs.getFloat(KEY_FULL_CM, TANK_FULL_CM_DEFAULT);
  tankLowCm  = prefs.getFloat(KEY_LOW_CM,  TANK_LOW_CM_DEFAULT);
  autoStartEnabled = prefs.getBool(KEY_AUTO, true);
  prefs.end();
  loadSchedulesFromPrefs();
}

// schedules persistence
void saveSchedulesToPrefs() {
  prefs.begin(PREF_NAMESPACE, false);
  prefs.putInt(KEY_SCHED_COUNT, schedCount);
  for (int i = 0; i < MAX_SCHEDULES; ++i) {
    String keyH = "sH" + String(i);
    String keyM = "sM" + String(i);
    prefs.putInt(keyH.c_str(), schedHour[i]);
    prefs.putInt(keyM.c_str(), schedMinute[i]);
  }
  prefs.end();
  // also show updated list on terminal
  printSchedulesToTerminal();
}

void loadSchedulesFromPrefs() {
  prefs.begin(PREF_NAMESPACE, true);
  schedCount = prefs.getInt(KEY_SCHED_COUNT, 0);
  if (schedCount < 0) schedCount = 0;
  if (schedCount > MAX_SCHEDULES) schedCount = MAX_SCHEDULES;
  for (int i = 0; i < MAX_SCHEDULES; ++i) {
    String keyH = "sH" + String(i);
    String keyM = "sM" + String(i);
    schedHour[i] = prefs.getInt(keyH.c_str(), 0);
    schedMinute[i] = prefs.getInt(keyM.c_str(), 0);
    lastTriggerYdayForSched[i] = -1;
  }
  prefs.end();
  // show initial list
  printSchedulesToTerminal();
}

// print schedules to terminal (V3) and Serial
void printSchedulesToTerminal() {
  termPrintln("=== Saved Schedules ===");
  if (schedCount == 0) {
    termPrintln("(none)");
    return;
  }
  for (int i = 0; i < schedCount; ++i) {
    termPrintln(String("(") + String(i+1) + ") " + format12(schedHour[i], schedMinute[i]));
  }
}

// start/stop filling
void startFilling(const char* reason) {
  if (filling) { termPrintln("Already filling."); pushRelayStateToBlynk(); return; }
  if (!(tankFullCm > 0 && tankLowCm > 0 && tankFullCm < tankLowCm)) {
    termPrintln("Cannot start: thresholds invalid."); pushRelayStateToBlynk(); return;
  }
  float d = readUltrasonicDistance();
  if (d >= 0 && d <= tankFullCm) { termPrintln("Tank already full."); pushRelayStateToBlynk(); return; }
  filling = true; fillStartMs = millis();
  applyRelay(true);
  termPrintln(String("=== FILL STARTED (") + reason + ") ===");
  float lvl = getWaterLevelPercentUsingThresholds(readUltrasonicDistance());
  pushRelayStateToBlynk(lvl);
}

void stopFilling(const char* reason) {
  if (!filling) { termPrintln("Not filling."); pushRelayStateToBlynk(); return; }
  filling = false;
  applyRelay(false);
  termPrintln(String("=== FILL STOPPED (") + reason + ") ===");
  float lvl = getWaterLevelPercentUsingThresholds(readUltrasonicDistance());
  pushRelayStateToBlynk(lvl);
}

// serial-style schedule helpers
bool addSchedule(int h, int m) {
  if (schedCount >= MAX_SCHEDULES) return false;
  schedHour[schedCount] = h;
  schedMinute[schedCount] = m;
  schedCount++;
  saveSchedulesToPrefs();
  return true;
}

bool deleteScheduleIndex(int idx1based) {
  int idx = idx1based - 1;
  if (idx < 0 || idx >= schedCount) return false;
  for (int i = idx; i < schedCount - 1; ++i) {
    schedHour[i] = schedHour[i+1];
    schedMinute[i] = schedMinute[i+1];
  }
  schedCount--;
  saveSchedulesToPrefs();
  return true;
}

void clearAllSchedules() {
  schedCount = 0;
  saveSchedulesToPrefs();
}

// parse time string like "10:30AM" or "07:05" -> 24h hh/mm
bool parseTimeStringTo24(const String &s, int &outH, int &outM) {
  String str = s; str.trim(); str.toUpperCase(); str.replace(" ", "");
  bool hasAM = str.endsWith("AM"); bool hasPM = str.endsWith("PM");
  String timePart = str;
  String ap;
  if (hasAM || hasPM) { ap = str.substring(str.length()-2); timePart = str.substring(0, str.length()-2); }
  int colon = timePart.indexOf(':'); if (colon <= 0) return false;
  String sh = timePart.substring(0, colon); String sm = timePart.substring(colon+1);
  if (sh.length()==0 || sm.length()==0) return false;
  int hh = sh.toInt(); int mm = sm.toInt();
  if (mm < 0 || mm > 59) return false;
  if (hasAM || hasPM) {
    if (hh < 1 || hh > 12) return false;
    if (ap == "AM") { if (hh == 12) hh = 0; } else { if (hh != 12) hh += 12; }
  } else {
    if (hh < 0 || hh > 23) return false;
  }
  outH = hh; outM = mm; return true;
}

// Terminal command processing
// - Add: "Set 10:00 AM" (append)
// - Delete: "Delete 1"
// - Legacy commands also supported
void processTerminalCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  String up = cmd; up.toUpperCase();

  // Delete command
  if (up.startsWith("DELETE")) {
    int pos = 6;
    while (pos < (int)cmd.length() && isSpace(cmd[pos])) pos++;
    String idxStr = cmd.substring(pos); idxStr.trim();
    if (idxStr.endsWith(")")) idxStr = idxStr.substring(0, idxStr.length()-1);
    int idx = idxStr.toInt();
    if (idx <= 0) { termPrintln("Delete: invalid index."); return; }
    if (idx > schedCount) { termPrintln("Delete: index out of range."); return; }
    if (deleteScheduleIndex(idx)) { termPrintln(String("Deleted schedule ") + idx); printSchedulesToTerminal(); }
    else termPrintln("Delete failed.");
    return;
  }

  // Set (append) command: "SET hh:mmAM/PM" or "SET HH:MM"
  if (up.startsWith("SET ")) {
    String arg = cmd.substring(4);
    arg.trim();
    int h, m;
    if (!parseTimeStringTo24(arg, h, m)) { termPrintln("Invalid time format. Use: Set 10:00 AM or Set 22:00"); return; }
    if (addSchedule(h, m)) {
      termPrintln(String("Added schedule: ") + format12(h,m));
      printSchedulesToTerminal();
    } else {
      termPrintln("Add failed: max schedules reached.");
    }
    return;
  }

  // Other terminal commands (legacy/additional)
  if (up.startsWith("ADDSCHED ")) {
    String arg = cmd.substring(9);
    int h, m;
    if (!parseTimeStringTo24(arg, h, m)) { termPrintln("Invalid time. Use ADDSCHED 10:00AM"); return; }
    if (addSchedule(h, m)) { termPrintln(String("Schedule added: ") + format12(h,m)); printSchedulesToTerminal(); }
    else termPrintln("Cannot add schedule: max reached.");
    return;
  } else if (up.startsWith("DELSCHED ")) {
    String arg = cmd.substring(9);
    int idx = arg.toInt();
    if (idx <= 0) { termPrintln("Specify index e.g. DELSCHED 1"); return; }
    if (deleteScheduleIndex(idx)) { termPrintln(String("Deleted schedule ") + idx); printSchedulesToTerminal(); }
    else termPrintln("Invalid index.");
    return;
  } else if (up == "LISTSCHED") {
    printSchedulesToTerminal();
    return;
  } else if (up == "CLEARSCHEDS") {
    clearAllSchedules();
    termPrintln("All schedules cleared.");
    return;
  }

  if (up == "SHOW") { printStatusToTerminal(); return; }
  else if (up == "CLEAR") {
    if (schedCount>0) { deleteScheduleIndex(1); termPrintln("Cleared schedule 1"); printSchedulesToTerminal(); }
    else termPrintln("No schedule to clear.");
    return;
  } else if (up == "START") { startFilling("Manual"); return; }
  else if (up == "STOP") { stopFilling("Manual"); return; }
  else if (up == "HELP") {
    termPrintln("Commands (via V3 Blynk Terminal):");
    termPrintln(" Set 10:00 AM      -> add schedule (append)");
    termPrintln(" Delete 1          -> delete schedule #1");
    termPrintln(" ADDSCHED 10:00AM  -> add (legacy)");
    termPrintln(" DELSCHED n        -> delete (legacy)");
    termPrintln(" LISTSCHED | CLEARSCHEDS");
    termPrintln(" START | STOP | SHOW | HELP");
    termPrintln("To replace: Delete n, then Set hh:mm");
    return;
  }

  // If line looks like plain time without "Set", we reject and prompt to use "Set"
  {
    int h, m;
    if (parseTimeStringTo24(cmd, h, m)) {
      termPrintln("Please use 'Set hh:mm' to add. Example: Set 10:00 AM");
      return;
    }
  }

  termPrintln("Unknown command. Type HELP.");
}

// status print to terminal
void printStatusToTerminal() {
  struct tm timeinfo; getLocalTime(&timeinfo);
  termPrintln("----- Status -----");
  termPrintln(String("Now: ") + time12String(timeinfo));
  printSchedulesToTerminal();
  termPrintln(String("Filling: ") + (filling ? "YES":"NO"));
  float d = readUltrasonicDistance();
  if (d < 0) termPrintln("Distance: (timeout)");
  else {
    termPrintln(String("Distance: ") + String(d,1) + " cm");
    float lvl = getWaterLevelPercentUsingThresholds(d);
    if (lvl >= 0) termPrintln(String("Level: ") + String(lvl,1) + " %");
    else termPrintln("Level: (thresholds not set)");
  }
  termPrintln(String("Thresholds -> FULL: ") + String(tankFullCm,2) + " cm | LOW: " + String(tankLowCm,2) + " cm | AUTO: " + (autoStartEnabled ? "ON":"OFF"));
  termPrintln("------------------");
}

// format 24->12 helper
String format12(int hour24, int minute) {
  int hh = hour24 % 12;
  if (hh == 0) hh = 12;
  String ampm = (hour24 >= 12) ? "PM" : "AM";
  char buf[16];
  snprintf(buf, sizeof(buf), "%02d:%02d %s", hh, minute, ampm.c_str());
  return String(buf);
}

String time12String(struct tm &t) {
  char buf[64];
  strftime(buf, sizeof(buf), "%Y-%m-%d %I:%M:%S %p %Z", &t);
  return String(buf);
}

// setup + loop
String inputBuffer = "";

void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  applyRelay(false); // Ensure relay is off initially
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  loadSettingsFromPrefs();

  termPrintln("\n\n=== ESP32 Tank Manager (Blynk Terminal V3) ===");
  termPrintln(String("Defaults FULL=") + String(tankFullCm,2) + "cm LOW=" + String(tankLowCm,2) + "cm | Auto=" + (autoStartEnabled?"ON":"OFF"));
  termPrintln(String("Relay is Active ") + (RELAY_ACTIVE_HIGH ? "HIGH":"LOW"));

  // connect Blynk (also WiFi)
  termPrintln("Connecting to Blynk...");
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, password);

  // NTP
  configTzTime("IST-5:30", "pool.ntp.org", "time.nist.gov");
  termPrintln("Waiting for NTP sync...");
  struct tm timeinfo; int waited=0;
  while (!getLocalTime(&timeinfo) && waited < 15) { delay(1000); waited++; }
  if (getLocalTime(&timeinfo)) termPrintln(String("Time: ") + time12String(timeinfo));
  else termPrintln("NTP sync not ready.");

  // print initial schedules to terminal
  printSchedulesToTerminal();
  float initLvl = getWaterLevelPercentUsingThresholds(readUltrasonicDistance());
  pushRelayStateToBlynk(initLvl);

  termPrintln("Type HELP in the Blynk Terminal (V3) for commands.");
}

void loop() {
  Blynk.run();

  unsigned long now = millis();

  // periodic status print (every 8s)
  if (now - lastStatusMs > 8000) { printStatusToTerminal(); lastStatusMs = now; }

  // ultrasonic read loop
  if (now - lastUltrasonicMs >= READ_INTERVAL_MS) {
    lastUltrasonicMs = now;
    float d = readUltrasonicDistance();
    float lvl = getWaterLevelPercentUsingThresholds(d);

    if (lvl >= 0.0) {
      pushRelayStateToBlynk(lvl);
      // critical-low percent auto-start (<= CRITICAL_LOW_PERCENT)
      if (lvl <= CRITICAL_LOW_PERCENT && !filling) {
        termPrintln(String("CRITICAL low (") + String(lvl,1) + "%) -> auto-start");
        startFilling("CriticalLow Auto");
        pushRelayStateToBlynk(lvl);
      }
    }

    // filling checks
    if (filling) {
      if (d >= 0 && tankFullCm > 0 && d <= tankFullCm) {
        stopFilling("Tank Full (threshold reached)");
        pushRelayStateToBlynk(lvl);
      }
      if (millis() - fillStartMs > MAX_RUNTIME) {
        stopFilling("Max runtime reached");
        pushRelayStateToBlynk(lvl);
      }
    } else {
      // low-level auto-start based on tankLowCm and consecutive readings
      if (autoStartEnabled && d >= 0 && tankLowCm > 0 && tankFullCm > 0 && tankFullCm < tankLowCm) {
        if (d >= tankLowCm) {
          emptyCounter++;
          if (emptyCounter >= REQUIRED_EMPTY_COUNT) {
            startFilling("Auto-start on LOW");
            pushRelayStateToBlynk(lvl);
            emptyCounter = 0;
          }
        } else emptyCounter = 0;
      } else emptyCounter = 0;
    }
  }

  // scheduling check across saved schedules
  struct tm tnow;
  if (getLocalTime(&tnow) && schedCount > 0) {
    int yday = tnow.tm_yday;
    for (int i = 0; i < schedCount; ++i) {
      if (!filling && tnow.tm_hour == schedHour[i] && tnow.tm_min == schedMinute[i] && lastTriggerYdayForSched[i] != yday) {
           lastTriggerYdayForSched[i] = yday;
          // print index (1-based) + time, then trigger
           termPrintln(String("Triggering scheduled fill ( ") + String(i+1) + ") " + format12(schedHour[i], schedMinute[i]) + ")");
           startFilling("Scheduled");
           float lvl = getWaterLevelPercentUsingThresholds(readUltrasonicDistance());
           pushRelayStateToBlynk(lvl);
           break; // start only once even if multiple schedules at same minute
        }
    }
  }

  delay(10);
}
