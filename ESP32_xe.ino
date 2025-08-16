#define BLYNK_TEMPLATE_ID "TMPL6ApKlzwb_"
#define BLYNK_TEMPLATE_NAME "team"
#define BLYNK_AUTH_TOKEN "9c16QuDIqvaHqtHw95p60runk0e8bba4"

// Include Blynk and Bluepad32 libraries
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Bluepad32.h>

#include <ESP32Servo.h>
#include <HTTPClient.h>
#include <ESP_Mail_Client.h>

#define servoPin  26
Servo servo;

#define IN1   16    // Pin 6 of L298
#define IN2   17    // Pin 7 of L298
#define IN3   32    // Pin 9 of L298
#define IN4   33    // Pin 10 of L298

const int trig_pin = 5;
const int echo_pin = 4;
long duration;
float distanceCm;
#define SOUND_SPEED 0.034
#define CM_TO_INCH 0.393701
float dockhoangcach;

// Email configuration
#define SMTP_HOST "smtp.gmail.com"
#define SMTP_PORT 465
#define AUTHOR_EMAIL "futherr123@gmail.com"
#define AUTHOR_PASSWORD "bjbm vokp sgmv wtmn"
#define RECIPIENT_EMAIL "behgdn@gmail.com"
SMTPSession smtp;
bool emailSent = false;

#include <PID_v1.h>
uint8_t speed_robot = 255;
int8_t check_out = 0;
double Setpoint = 0, InputPID, OutputPID;
double error = 0;
uint8_t flag_zero = 0;
double Kp = 35, Ki = 0.04555555, Kd = 11.898989;
PID myPID(&InputPID, &OutputPID, &Setpoint, Kp, Ki, Kd, DIRECT);

#define Line_0 36
#define Line_1 39
#define Line_2 34
#define Line_3 35
#define Line_4 18
byte ss0, ss1, ss2, ss3, ss4;

#define NUT_LEN      0x0100
#define NUT_XUONG    0x0200
#define NUT_TRAI     0x0800
#define NUT_PHAI     0x0400
#define NUT_TAMGIAC  0x0008
#define NUT_X        0x0001
#define NUT_VUONG    0x0004
#define NUT_TRON     0x0002

ControllerPtr myControllers[BP32_MAX_GAMEPADS];
uint16_t buff_read_gamepad = 0;

// WiFi credentials
const char* ssid = "Croissant";
const char* password = "12345678";
const char* serverUrl = "http://192.168.39.44:80/demo/upload.php";

// Variables to track button states
bool isMovingForward = false;
bool isMovingBackward = false;
bool isTurningLeft = false;
bool isTurningRight = false;
bool isLineFollowing = false;

void onConnectedController(ControllerPtr ctl) {
  bool foundEmptySlot = false;
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == nullptr) {
      Serial.printf("CALLBACK: Controller is connected, index=%d\n", i);
      myControllers[i] = ctl;
      foundEmptySlot = true;
      break;
    }
  }
  if (!foundEmptySlot) {
    Serial.println("CALLBACK: Controller connected, but could not found empty slot");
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

int kiemtra_nut(uint16_t buff_gamepad) {
  if ((buff_gamepad & buff_read_gamepad) != 0) return 1;
  return 0;
}

void processControllers() {
  static bool lastTriangleState = false; // Track the previous state of NUT_TAMGIAC
  for (auto myController : myControllers) {
    if (myController && myController->isConnected() && myController->hasData()) {
      if (myController->isGamepad()) {
        dumpGamepad(myController);

        // Handle gamepad inputs
        if (kiemtra_nut(NUT_LEN) == 1) {
          if (kiemtra_nut(NUT_TRON) == 1) {
            isTurningRight = true;
            xoayphai();
            sendButtonData("right");
          } else if (kiemtra_nut(NUT_VUONG) == 1) {
            isTurningLeft = true;
            xoaytrai();
            sendButtonData("left");
          } else {
            isMovingForward = true;
            dithang();
            sendButtonData("forward");
          }
        } else if (kiemtra_nut(NUT_XUONG) == 1) {
          isMovingBackward = true;
          lui();
          sendButtonData("back");
        } else if (kiemtra_nut(NUT_TRAI) == 1) {
          isTurningLeft = true;
          xoaytrai();
          sendButtonData("left");
        } else if (kiemtra_nut(NUT_PHAI) == 1) {
          isTurningRight = true;
          xoayphai();
          sendButtonData("right");
        } else if (kiemtra_nut(NUT_TAMGIAC) == 1) {
          if (!lastTriangleState) { // Detect rising edge (button newly pressed)
            isLineFollowing = !isLineFollowing; // Toggle the state
            if (!isLineFollowing) {
              stop(); // Stop the robot when line following is turned off
            }
            lastTriangleState = true; // Update the button state
          }
        } else {
          lastTriangleState = false; // Button is not pressed, reset state
          if (!isLineFollowing) {
            isMovingForward = false;
            isMovingBackward = false;
            isTurningLeft = false;
            isTurningRight = false;
            stop();
          }
        }
      }
    }
  }
}

// Blynk Virtual Pin Handlers
BLYNK_WRITE(V0) { // tien [V0] - Forward
  int value = param.asInt();
  if (value == 1) {
    isMovingForward = true;
    dithang();
    sendButtonData("forward");
  } else {
    isMovingForward = false;
    if (!isMovingBackward && !isTurningLeft && !isTurningRight && !isLineFollowing) {
      stop();
    }
  }
}

BLYNK_WRITE(V1) { // lui [V1] - Backward
  int value = param.asInt();
  if (value == 1) {
    isMovingBackward = true;
    lui();
    sendButtonData("back");
  } else {
    isMovingBackward = false;
    if (!isMovingForward && !isTurningLeft && !isTurningRight && !isLineFollowing) {
      stop();
    }
  }
}

BLYNK_WRITE(V2) { // trai [V2] - Turn Left
  int value = param.asInt();
  if (value == 1) {
    isTurningLeft = true;
    xoaytrai();
    sendButtonData("left");
  } else {
    isTurningLeft = false;
    if (!isMovingForward && !isMovingBackward && !isTurningRight && !isLineFollowing) {
      stop();
    }
  }
}

BLYNK_WRITE(V3) { // phai [V3] - Turn Right
  int value = param.asInt();
  if (value == 1) {
    isTurningRight = true;
    xoayphai();
    sendButtonData("right");
  } else {
    isTurningRight = false;
    if (!isMovingForward && !isMovingBackward && !isTurningLeft && !isLineFollowing) {
      stop();
    }
  }
}

BLYNK_WRITE(V4) { // doduong [V4] - Line Following and Obstacle Avoidance
  static bool lastV4State = false; // Track the previous state of V4
  int value = param.asInt();
  if (value == 1 && !lastV4State) { // Detect rising edge (button newly pressed)
    isLineFollowing = !isLineFollowing; // Toggle the state
    if (!isLineFollowing) {
      stop(); // Stop the robot when line following is turned off
    }
    Blynk.virtualWrite(V4, isLineFollowing); // Update Blynk button state
  }
  lastV4State = (value == 1); // Update the previous state
}

void sendButtonData(String button) {
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.begin(serverUrl);
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");

    String postData = "button=" + button;
    int httpResponseCode = http.POST(postData);

    if (httpResponseCode > 0) {
      String response = http.getString();
      Serial.println("HTTP Response code: " + String(httpResponseCode));
      Serial.println("Server response: " + response);
    } else {
      Serial.println("Error on HTTP request: " + String(httpResponseCode));
    }
    http.end();
  } else {
    Serial.println("WiFi not connected");
  }
}

void sendEmailNotification(float distance) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not connected, cannot send email");
    return;
  }

  ESP_Mail_Session session;
  session.server.host_name = SMTP_HOST;
  session.server.port = SMTP_PORT;
  session.login.email = AUTHOR_EMAIL;
  session.login.password = AUTHOR_PASSWORD;
  session.login.user_domain = "";

  SMTP_Message message;
  message.sender.name = "ESP32 Robot";
  message.sender.email = AUTHOR_EMAIL;
  message.subject = "Obstacle Detected";
  message.addRecipient("Recipient", RECIPIENT_EMAIL);

  String htmlMsg = "<!DOCTYPE html><html>";
  htmlMsg += "<head><style>";
  htmlMsg += "body { font-family: Arial, sans-serif; margin: 0; padding: 20px; background-color: #f4f4f4; }";
  htmlMsg += ".container { max-width: 600px; margin: auto; background: #ffffff; padding: 20px; border-radius: 8px; box-shadow: 0 0 10px rgba(0,0,0,0.1); }";
  htmlMsg += "h2 { color: #d32f2f; }";
  htmlMsg += "p { font-size: 16px; color: #333333; }";
  htmlMsg += ".highlight { font-weight: bold; color: #d32f2f; }";
  htmlMsg += ".footer { margin-top: 20px; font-size: 12px; color: #777777; }";
  htmlMsg += "</style></head>";
  htmlMsg += "<body>";
  htmlMsg += "<div class='container'>";
  htmlMsg += "<h2>Obstacle Detection Alert</h2>";
  htmlMsg += "<p>Warning: An obstacle has been detected by the ESP32 Robot!</p>";
  htmlMsg += "<p>Distance to obstacle: <span class='highlight'>" + String(distance, 1) + " cm</span></p>";
  htmlMsg += "<p>Please take appropriate action to ensure the robot's safety.</p>";
  htmlMsg += "<div class='footer'>This is an automated message from your ESP32 Robot.</div>";
  htmlMsg += "</div></body></html>";

  message.html.content = htmlMsg.c_str();
  message.html.charSet = "utf-8";
  message.html.transfer_encoding = Content_Transfer_Encoding::enc_7bit;

  message.text.content = "";
  message.text.charSet = "us-ascii";
  message.text.transfer_encoding = Content_Transfer_Encoding::enc_7bit;

  if (!smtp.connect(&session)) {
    Serial.println("Error connecting to SMTP server: " + String(smtp.errorReason()));
    return;
  }

  if (!MailClient.sendMail(&smtp, &message)) {
    Serial.println("Error sending email: " + String(smtp.errorReason()));
  } else {
    Serial.println("Email sent successfully");
  }
}

void setup() {
  Serial.begin(115200);

  // Connect to WiFi
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected");
  Serial.println("IP address: " + WiFi.localIP().toString());

  // Connect to Blynk
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, password);
  Serial.println("Connected to Blynk IoT");

  // Initialize email client
  MailClient.networkReconnect(true);
  smtp.debug(1);

  // Initialize Bluepad32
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
  Blynk.run(); // Run Blynk
  bool dataUpdated = BP32.update(); // Update Bluepad32
  if (dataUpdated) processControllers();

  // Line Following and Obstacle Avoidance Mode
  if (isLineFollowing) {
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
        sendButtonData("left");
        delay(300);
        stop();
        delay(500);
        dithang();
        sendButtonData("forward");
        delay(500);
        stop();
        delay(500);
        xoayphai();
        sendButtonData("right");
        delay(300);
      } else {
        servo.write(30);
        delay(1000);
        dockhoangcach = doc_KhoangCach();
        if (dockhoangcach > 20) {
          servo.write(90);
          delay(0);
          xoayphai();
          sendButtonData("right");
          delay(100);
          stop();
          delay(200);
          dithang();
          sendButtonData("forward");
          delay(200);
          stop();
          delay(200);
          xoaytrai();
          sendButtonData("left");
          delay(100);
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

void do_line(void) {
  if ((ss0 == 0) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    error = 4;
  } else if ((ss0 == 0) && (ss1 == 0) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    error = 3;
  } else if ((ss0 == 1) && (ss1 == 0) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    error = 2;
  } else if ((ss0 == 1) && (ss1 == 0) && (ss2 == 0) && (ss3 == 1) && (ss4 == 1)) {
    error = 0;
  } else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 0) && (ss3 == 1) && (ss4 == 1)) {
    error = 0;
  } else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 0) && (ss3 == 0) && (ss4 == 1)) {
    error = 0;
  } else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 0) && (ss4 == 1)) {
    error = -2;
  } else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 0) && (ss4 == 0)) {
    error = -3;
  } else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 0)) {
    error = -4;
  } else if ((ss0 == 1) && (ss1 == 1) && (ss2 == 1) && (ss3 == 1) && (ss4 == 1)) {
    if (error == -4) error = -5;
    else if (error == 4) error = 5;
  } else if ((ss0 == 0) && (ss1 == 0) && (ss2 == 0) && (ss3 == 0) && (ss4 == 0)) {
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
  } else if (duty_value == 0) {
    speed_a = speed_b = 0;
  } else if (duty_value < -1) {
    speed_a = -speed_zero;
    speed_b = -duty_value;
    if (speed_b > 125) speed_b = 125;
  }

  if (duty_value > 160) {
    analogWrite(IN1, speed_zero);
    analogWrite(IN2, 0);
    analogWrite(IN3, 0);
    analogWrite(IN4, speed_zero);
  } else if (duty_value < -160) {
    analogWrite(IN3, speed_zero);
    analogWrite(IN4, 0);
    analogWrite(IN1, 0);
    analogWrite(IN2, speed_zero);
  } else {
    analogWrite(IN3, speed_b + speed_zero);
    analogWrite(IN4, 0);
    analogWrite(IN1, speed_a + speed_zero);
    analogWrite(IN2, 0);
  }

  Serial.print("duty_value: ");
  Serial.print(duty_value);
  Serial.print(" | speed_a: ");
  Serial.print(speed_a + speed_zero);
  Serial.print(" | speed_b: ");
  Serial.print(speed_b + speed_zero);
  Serial.println();
}

uint16_t doc_KhoangCach(void) {
  digitalWrite(trig_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(trig_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig_pin, LOW);
  duration = pulseIn(echo_pin, HIGH);
  distanceCm = duration * SOUND_SPEED / 2;
  Serial.print("Distance (cm): ");
  Serial.println(distanceCm);

  if (distanceCm < 15 && !emailSent) {
    stop(); // Stop the robot temporarily
    sendEmailNotification(distanceCm); // Send email notification
    emailSent = true;
  } else if (distanceCm >= 15 && emailSent) {
    emailSent = false; // Reset emailSent flag
  }

  delay(10);
  return distanceCm;
}
