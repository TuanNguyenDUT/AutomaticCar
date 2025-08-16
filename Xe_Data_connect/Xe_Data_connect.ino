#include <Bluepad32.h>
#include <PS2X_lib.h>  // for v1.6
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>

#define servoPin 26
Servo servo;

#define IN1 16    // Pin 6 of L298.
#define IN2 17    // Pin 7 of L298.
#define IN3 32    // Pin 9 of L298.
#define IN4 33    // Pin 10 of L298.

const int trig_pin = 5;
const int echo_pin = 4;
long duration;
float distanceCm;
#define SOUND_SPEED 0.034
#define CM_TO_INCH 0.393701
float dockhoangcach;

#include <PID_v1.h>
uint8_t speed_robot = 255;  // set robot speed (PWM value), 0 < speed_robot < 256
int8_t check_out = 0;
// Define Variables we'll be connecting to
double Setpoint = 0, InputPID, OutputPID;
double error = 0;
uint8_t flag_zero = 0;
// double Kp=15, Ki=0.045, Kd=12;
double Kp = 35, Ki = 0.04555555, Kd = 11.898989;
PID myPID(&InputPID, &OutputPID, &Setpoint, Kp, Ki, Kd, DIRECT);

// Line sensor pins
#define Line_0 36
#define Line_1 39
#define Line_2 34
#define Line_3 35
#define Line_4 18
byte ss0, ss1, ss2, ss3, ss4;

// Gamepad button definitions
#define NUT_LEN 0x0100
#define NUT_XUONG 0x0200
#define NUT_TRAI 0x0800
#define NUT_PHAI 0x0400
#define NUT_TAMGIAC 0x0008
#define NUT_X 0x0001
#define NUT_VUONG 0x0004
#define NUT_TRON 0x0002

ControllerPtr myControllers[BP32_MAX_GAMEPADS];
uint16_t buff_read_gamepad = 0;

// Function prototypes
void onConnectedController(ControllerPtr ctl);
void onDisconnectedController(ControllerPtr ctl);
void dumpGamepad(ControllerPtr ctl);
void processControllers();
int kiemtra_nut(uint16_t buff_gamepad);
void dithang();
void rephai();
void retrai();
void lui();
void xoaytrai();
void xoayphai();
void stop();
void do_line();
void motorControl(int16_t duty_value);
uint16_t doc_KhoangCach();

const char *ssid = "Croissant";
const char *password = "12345678";

void setup() {
  Serial.begin(115200);
  WiFi.begin(ssid, password);
  Serial.print("Connecting");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nConnected to WiFi");
  Serial.println(WiFi.localIP());

  Serial.printf("Firmware: %s\n", BP32.firmwareVersion());
  const uint8_t* addr = BP32.localBdAddress();
  Serial.printf("BD Addr: %2X:%2X:%2X:%2X:%2X:%2X\n", addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stop();

  pinMode(Line_0, INPUT);
  pinMode(Line_1, INPUT);
  pinMode(Line_2, INPUT);
  pinMode(Line_3, INPUT);
  pinMode(Line_4, INPUT);

  myPID.SetSampleTime(1);
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(-speed_robot, speed_robot);

  pinMode(0, INPUT);

  servo.attach(servoPin);
  servo.write(90);

  pinMode(trig_pin, OUTPUT);
  pinMode(echo_pin, INPUT);
}

void loop() {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin("http://192.168.140.44:80/demopostdemo.php");
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");

    int adcvalue = analogRead(34);
    String postData = "status=" + String(adcvalue) + "&station=A";

    int httpResponseCode = http.POST(postData);

    String response = http.getString();
    Serial.println(httpResponseCode);
    Serial.println(response);

    http.end();
  }

  bool dataUpdated = BP32.update();
  if (dataUpdated) processControllers();

  delay(10);

  if (digitalRead(0) == 0) {
    BP32.forgetBluetoothKeys();
    delay(2000);
  }

  if (kiemtra_nut(NUT_LEN) == 1) {
    if (kiemtra_nut(NUT_TRON) == 1) rephai();
    else if (kiemtra_nut(NUT_VUONG) == 1) retrai();
    else dithang();
  }
  else if (kiemtra_nut(NUT_XUONG) == 1) lui();
  else if (kiemtra_nut(NUT_TRAI) == 1) xoaytrai();
  else if (kiemtra_nut(NUT_PHAI) == 1) xoayphai();
  else stop();

  if (kiemtra_nut(NUT_TAMGIAC) == 1) {
    while (1) {
      dockhoangcach = doc_KhoangCach();
      if (dockhoangcach < 15) {
        stop();
        delay(1000);
        servo.write(150);
        delay(1000);
        dockhoangcach = doc_KhoangCach();
        if (dockhoangcach > 20) {
          servo.write(90);
          delay(500);
          xoaytrai();
          delay(300);
          stop();
          delay(500);
          dithang();
          delay(500);
          stop();
          delay(500);
          xoayphai();
          delay(300);
        } else {
          servo.write(30);
          delay(1000);
          dockhoangcach = doc_KhoangCach();
          if (dockhoangcach > 20) {
            servo.write(90);
            delay(500);
            xoayphai();
            delay(300);
            stop();
            delay(500);
            dithang();
            delay(500);
            stop();
            delay(500);
            xoaytrai();
            delay(300);
          }
        }
      }

      ss0 = digitalRead(Line_0);
      ss1 = digitalRead(Line_1);
      ss2 = digitalRead(Line_2);
      ss3 = digitalRead(Line_3);
      ss4 = digitalRead(Line_4);

      Setpoint = 0;
      do_line();
      InputPID = error;
      myPID.Compute();
      motorControl(OutputPID);
    }
  }
}

void onConnectedController(ControllerPtr ctl) {
  bool foundEmptySlot = false;
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == nullptr) {
      Serial.printf("CALLBACK: Controller is connected, index=%d\n", i);
      ControllerProperties properties = ctl->getProperties();
      Serial.printf("Controller model: %s, VID=0x%04x, PID=0x%04x\n", ctl->getModelName().c_str(), properties.vendor_id, properties.product_id);
      myControllers[i] = ctl;
      foundEmptySlot = true;
      break;
    }
  }
  if (!foundEmptySlot) {
    Serial.println("CALLBACK: Controller connected, but could not find empty slot");
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  bool foundController = false;
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == ctl) {
      Serial.printf("CALLBACK: Controller disconnected from index=%d\n", i);
      myControllers[i] = nullptr;
      foundController = true;
      break;
    }
  }
  if (!foundController) {
    Serial.println("CALLBACK: Controller disconnected, but not found in myControllers");
  }
}

void dumpGamepad(ControllerPtr ctl) {
  buff_read_gamepad = ctl->dpad();
  buff_read_gamepad = (buff_read_gamepad << 8) + ctl->buttons();
}

void processControllers() {
  for (auto myController : myControllers) {
    if (myController && myController->isConnected() && myController->hasData()) {
      if (myController->isGamepad()) {
        dumpGamepad(myController);
      }
    }
  }
}

int kiemtra_nut(uint16_t buff_gamepad) {
  if ((buff_gamepad & buff_read_gamepad) != 0) return 1;
  return 0;
}

void dithang() {
  analogWrite(IN1, 255);
  analogWrite(IN2, 0);
  analogWrite(IN3, 255);
  analogWrite(IN4, 0);
}

void rephai() {
  analogWrite(IN1, 255);
  analogWrite(IN2, 0);
  analogWrite(IN3, 100);
  analogWrite(IN4, 0);
}

void retrai() {
  analogWrite(IN1, 100);
  analogWrite(IN2, 0);
  analogWrite(IN3, 255);
  analogWrite(IN4, 0);
}

void lui() {
  analogWrite(IN1, 0);
  analogWrite(IN2, 255);
  analogWrite(IN3, 0);
  analogWrite(IN4, 255);
}

void xoaytrai() {
  analogWrite(IN1, 0);
  analogWrite(IN2, 255);
  analogWrite(IN3, 255);
  analogWrite(IN4, 0);
}

void xoayphai() {
  analogWrite(IN1, 255);
  analogWrite(IN2, 0);
  analogWrite(IN3, 0);
  analogWrite(IN4, 255);
}

void stop() {
  analogWrite(IN1, 0);
  analogWrite(IN2, 0);
  analogWrite(IN3, 0);
  analogWrite(IN4, 0);
}

void do_line() {
  if ((ss0 == 0) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    error = 4;
  }
  else if ((ss0 == 0) && (ss1 == 0) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    error = 3;
  }
  else if ((ss0 == 1) && (ss1 == 0) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    error = 2;
  }
  else if ((ss0 == 1) && (ss1 == 0) && (ss2 == 0) && (ss3 == 1) && (ss4 == 1)) {
    error = 0;
  }
  else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 0) && (ss3 == 1) && (ss4 == 1)) {
    error = 0;
  }
  else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 0) && (ss3 == 0) && (ss4 == 1)) {
    error = 0;
  }
  else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 0) && (ss4 == 1)) {
    error = -2;
  }
  else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 0) && (ss4 == 0)) {
    error = -3;
  }
  else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 0)) {
    error = -4;
  }
  else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    if (error == -4) error = -5;
    else if (error == 4) error = 5;
  }
  else if ((ss0 == 0) && (ss1 == 0) && (ss2 == 0) && (ss3 == 0) && (ss4 == 0)) {
    // No action
  }
}

void motorControl(int16_t duty_value) {
  int16_t speed_a, speed_b;
  int speed_zero = speed_robot / 2;
  if (duty_value > 1) {
    speed_b = -speed_zero;
    speed_a = duty_value;
    if (speed_a > 125) speed_a = 125;
  }
  else if (duty_value == 0) {
    speed_a = speed_b = 0;
  }
  else if (duty_value < -1) {
    speed_a = -speed_zero;
    speed_b = -duty_value;
    if (speed_b > 125) speed_b = 125;
  }

  if (duty_value > 160) {
    analogWrite(IN1, speed_zero);
    analogWrite(IN2, 0);
    analogWrite(IN3, 0);
    analogWrite(IN4, speed_zero);
  }
  else if (duty_value < -160) {
    analogWrite(IN3, speed_zero);
    analogWrite(IN4, 0);
    analogWrite(IN1, 0);
    analogWrite(IN2, speed_zero);
  }
  else {
    analogWrite(IN3, speed_b + speed_zero);
    analogWrite(IN4, 0);
    analogWrite(IN1, speed_a + speed_zero);
    analogWrite(IN2, 0);
  }
  Serial.print(duty_value);
  Serial.print("-");
  Serial.print(speed_zero);
  Serial.println(" ");
}

uint16_t doc_KhoangCach() {
  digitalWrite(trig_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(trig_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig_pin, LOW);

  duration = pulseIn(echo_pin, HIGH);
  distanceCm = duration * SOUND_SPEED / 2;

  Serial.print("Distance (cm): ");
  Serial.println(distanceCm);

  delay(10);

  return distanceCm;
}
