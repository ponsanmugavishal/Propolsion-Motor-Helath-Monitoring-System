#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>

const char* WIFI_SSID = "";
const char* WIFI_PASSWORD = "";

WebServer server(80);
LiquidCrystal_I2C lcd(0x27,16,2);
OneWire oneWire(13);
DallasTemperature tempSensor(&oneWire);

#define HALL_PIN 33
#define BUZZER_PIN 25
#define ENA_PIN 26
#define IN1_PIN 14
#define IN2_PIN 27
#define CURRENT_PIN 34
#define VOLTAGE_PIN 35
#define TRIG_PIN 4
#define ECHO_PIN 32
#define SD_CS 5
#define MPU_ADDR 0x68

const float ACS_ZERO_VOLTAGE = 0.8885;
const float ACS_SENSITIVITY = 0.185;
const float VOLTAGE_FACTOR = 4.9;

volatile unsigned long hallPulses = 0;
unsigned long lastRPMTime = 0;
unsigned long lastLogTime = 0;
int rpm = 0, pwmValue = 0;
float temperatureC = 0, currentA = 0;
float voltageV = 0, vibration = 0, distanceCm = 0;
String healthStatus = "STOP";
bool sdOK = false;

void IRAM_ATTR hallISR() {
  hallPulses++;
}

void mpuWrite(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

float readVibration() {
  byte d[6] = {0};
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6);
  for (int i=0; i<6 && Wire.available(); i++)
    d[i] = Wire.read();

  int16_t x = (d[0]<<8)|d[1];
  int16_t y = (d[2]<<8)|d[3];
  int16_t z = (d[4]<<8)|d[5];

  float ax=x/16384.0, ay=y/16384.0, az=z/16384.0;
  return fabs(sqrt(ax*ax+ay*ay+az*az)-1.0);
}

void readSensors() {
  tempSensor.requestTemperatures();
  float t = tempSensor.getTempCByIndex(0);
  if (t > -50 && t < 150) temperatureC = t;

  float sensorVoltage = analogRead(CURRENT_PIN)*3.3/4095.0;
  currentA = max(0.0f,(sensorVoltage-ACS_ZERO_VOLTAGE)/ACS_SENSITIVITY);
  if (currentA < 0.20) currentA = 0;

  voltageV = analogRead(VOLTAGE_PIN)*3.3/4095.0*VOLTAGE_FACTOR;
  if (voltageV < 0.3) voltageV = 0;

  vibration = readVibration();
}

float readDistance() {
  digitalWrite(TRIG_PIN,LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN,HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN,LOW);

  long duration = pulseIn(ECHO_PIN,HIGH,30000);
  if (!duration) return 300;
  return constrain(duration*0.0343/2.0,2,300);
}

void updateMotor() {
  distanceCm = readDistance();

  if (distanceCm > 30) pwmValue=0;
  else if (distanceCm > 20) pwmValue=80;
  else if (distanceCm > 10) pwmValue=140;
  else pwmValue=190;

  digitalWrite(IN1_PIN,HIGH);
  digitalWrite(IN2_PIN,LOW);
  ledcWrite(ENA_PIN,pwmValue);
}

void updateRPM() {
  unsigned long now=millis();
  if (now-lastRPMTime >= 1000) {
    noInterrupts();
    unsigned long pulses=hallPulses;
    hallPulses=0;
    interrupts();

    rpm=pulses*60000UL/(now-lastRPMTime);
    lastRPMTime=now;
  }
}

void updateHealth() {
  if (pwmValue==0) healthStatus="STOP";
  else if (temperatureC>70 || vibration>0.30 ||
           (voltageV>0 && voltageV<9))
    healthStatus="WARNING";
  else healthStatus="NORMAL";

  digitalWrite(BUZZER_PIN,healthStatus=="WARNING");
}

void updateLCD() {
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Temp:");
  lcd.print(temperatureC,1);
  lcd.print("C");

  lcd.setCursor(0,1);
  lcd.print("RPM:");
  lcd.print(rpm);
  lcd.print(" ");
  lcd.print(healthStatus);
}

void logToSD() {
  if (!sdOK) return;

  File file=SD.open("/motor.csv",FILE_APPEND);
  if (file) {
    file.printf("%lu,%.2f,%.3f,%.2f,%d,%.4f,%d,%.2f,%s\n",
      millis(),temperatureC,currentA,voltageV,rpm,
      vibration,pwmValue,distanceCm,healthStatus.c_str());
    file.close();
  }
}

String createJSON() {
  String json="{";
  json+="\"temperature\":"+String(temperatureC,2)+",";
  json+="\"current\":"+String(currentA,3)+",";
  json+="\"voltage\":"+String(voltageV,2)+",";
  json+="\"rpm\":"+String(rpm)+",";
  json+="\"vibration\":"+String(vibration,4)+",";
  json+="\"pwm\":"+String(pwmValue)+",";
  json+="\"distance\":"+String(distanceCm,2)+",";
  json+="\"health\":\""+healthStatus+"\"}";
  return json;
}

void handleRoot() {
  server.send(200,"text/html",
    "<h2>UAV Motor Health Monitoring</h2>"
    "<p>Live sensor data: <a href='/data'>View Data</a></p>"
    "<p><a href='/download'>Download CSV Data</a></p>");
}

void handleData() {
  server.sendHeader("Cache-Control","no-store");
  server.send(200,"application/json",createJSON());
}

void handleDownload() {
  if (!sdOK) {
    server.send(500,"text/plain","SD card unavailable");
    return;
  }

  File file=SD.open("/motor.csv",FILE_READ);
  if (!file) {
    server.send(404,"text/plain","CSV file not found");
    return;
  }

  server.sendHeader("Content-Disposition",
                    "attachment; filename=motor.csv");
  server.streamFile(file,"text/csv");
  file.close();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21,22);

  pinMode(BUZZER_PIN,OUTPUT);
  pinMode(IN1_PIN,OUTPUT);
  pinMode(IN2_PIN,OUTPUT);
  pinMode(TRIG_PIN,OUTPUT);
  pinMode(ECHO_PIN,INPUT);
  pinMode(HALL_PIN,INPUT_PULLUP);

  lcd.init();
  lcd.backlight();
  tempSensor.begin();

  mpuWrite(0x6B,0x00);
  mpuWrite(0x1C,0x00);
  mpuWrite(0x1A,0x03);

  analogReadResolution(12);
  analogSetPinAttenuation(CURRENT_PIN,ADC_11db);
  analogSetPinAttenuation(VOLTAGE_PIN,ADC_11db);

  ledcAttach(ENA_PIN,1000,8);
  ledcWrite(ENA_PIN,0);

  attachInterrupt(digitalPinToInterrupt(HALL_PIN),
                  hallISR,FALLING);

  SPI.begin(18,19,23,SD_CS);
  sdOK=SD.begin(SD_CS);

  if (sdOK && !SD.exists("/motor.csv")) {
    File file=SD.open("/motor.csv",FILE_WRITE);
    if (file) {
      file.println("Time_ms,Temperature_C,Current_A,Voltage_V,RPM,Vibration,PWM,Distance_cm,Health");
      file.close();
    }
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID,WIFI_PASSWORD);

  int attempts=0;
  while (WiFi.status()!=WL_CONNECTED && attempts<30) {
    delay(500);
    attempts++;
  }

  server.on("/",HTTP_GET,handleRoot);
  server.on("/data",HTTP_GET,handleData);
  server.on("/download",HTTP_GET,handleDownload);
  server.begin();

  lastRPMTime=millis();
}

void loop() {
  server.handleClient();
  updateMotor();
  readSensors();
  updateRPM();
  updateHealth();
  updateLCD();

  if (millis()-lastLogTime>=1000) {
    lastLogTime=millis();
    logToSD();
  }

  delay(20);
}