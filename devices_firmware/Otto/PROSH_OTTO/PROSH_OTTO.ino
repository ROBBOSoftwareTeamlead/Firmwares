#define FIRMWARE_VERSION "00005"
#include "Arduino.h"
#include "HC_SR04.h"
#include <EEPROM.h>
#include <Servo.h>

#define SERIAL_SPEED 57600
#define SERIAL_ADDRESS 0
#define SERIAL_RAW_SIZE 50
#define ECHO_INT 0

#define PIN_R 3
#define PIN_G 5
#define PIN_B 6

#define PIN_SONIC_ECHO 2
#define PIN_SONIC_TRIG 9

#define PIN_MATRIX_CS 10
#define PIN_MATRIX_CLK 11
#define PIN_MATRIX_DIN 12

#define PIN_BUZZER 13

#define PIN_LEFT_FOOT 14
#define PIN_RIGHT_FOOT 15
#define PIN_LEFT_LEG 16
#define PIN_RIGHT_LEG 17
#define PIN_LEFT_HAND 7
#define PIN_RIGHT_HAND 8

#define PIN_MICROPHONE A7

char chararrModel[21];
char chararrVersion[21];
char chararrPart[21];
char chararrSerial[21];
int MODEL_ID;
unsigned char i;

byte commandState;
const byte COMMAND_STATE_WAITING_COMMAND = 0;
const byte COMMAND_STATE_WAITING_DATA = 2;
const byte COMMAND_STATE_WAITING_CRC = 3;
// Байты одной команды приходят подряд: пауза дольше — обрывок (обрыв USB, мусор при подборе скорости хостом)
#define COMMAND_BYTE_TIMEOUT_MS 50

///////////////////////////////////////////////////////////////////////MATRIX
unsigned char now_led[8] = {0, 0, 0, 0, 0, 0, 0, 0};

void Write_Max7219_byte(unsigned char DATA) {
  unsigned char i;
  digitalWrite(PIN_MATRIX_CS, LOW);
  for (i = 8; i >= 1; i--) {
    digitalWrite(PIN_MATRIX_CLK, LOW);
    digitalWrite(PIN_MATRIX_DIN, DATA & 0x80);
    DATA = DATA << 1;
    digitalWrite(PIN_MATRIX_CLK, HIGH);
  }
}
void Write_Max7219(unsigned char address, unsigned char dat) {
  digitalWrite(PIN_MATRIX_CS, LOW);
  Write_Max7219_byte(address);
  Write_Max7219_byte(dat);
  digitalWrite(PIN_MATRIX_CS, HIGH);
}

void Init_MAX7219(void) {
  Write_Max7219(0x09, 0x00);
  Write_Max7219(0x0a, 0x03);
  Write_Max7219(0x0b, 0x07);
  Write_Max7219(0x0c, 0x01);
  Write_Max7219(0x0f, 0x00);
}
void cleaR() {
  for (i = 1; i < 9; i++)
    Write_Max7219(i, 0x00);
}
void updatE() {
  for (i = 1; i < 9; i++)
    Write_Max7219(i, now_led[i - 1]);
}
////////////////////////////////////////////////////ENDMATRIX
////////////////////////////////////////////////////SERIALNUMBER
// Поле серийного номера до '-' или конца строки; dst == NULL — пропустить поле
void readSerialField(const char *raw, byte &p, char *dst, byte size) {
  byte n = 0;
  while (p < SERIAL_RAW_SIZE && raw[p] != '-' && raw[p] != 0) {
    if (dst != NULL && n < size - 1)
      dst[n++] = raw[p];
    p++;
  }
  if (dst != NULL)
    dst[n] = 0;
  if (p < SERIAL_RAW_SIZE && raw[p] == '-')
    p++;
}

// Чистая EEPROM (0xFF) или серийный номер не того вида дают пустые поля и MODEL_ID 9999
void parseSerialNumber() {
  char raw[SERIAL_RAW_SIZE];
  EEPROM.get(SERIAL_ADDRESS, raw);
  raw[SERIAL_RAW_SIZE - 1] = 0;
  byte p = 0;
  readSerialField(raw, p, NULL, 0);
  readSerialField(raw, p, chararrModel, sizeof(chararrModel));
  readSerialField(raw, p, chararrVersion, sizeof(chararrVersion));
  readSerialField(raw, p, chararrPart, sizeof(chararrPart));
  byte n = 0;
  while (p < SERIAL_RAW_SIZE && raw[p] >= '0' && raw[p] <= '9' && n < sizeof(chararrSerial) - 1)
    chararrSerial[n++] = raw[p++];
  chararrSerial[n] = 0;

  if (strcmp(chararrModel, "R") == 0 && strcmp(chararrVersion, "1") == 0 &&
      (strcmp(chararrPart, "1") == 0 || strcmp(chararrPart, "2") == 0 ||
       strcmp(chararrPart, "3") == 0 || strcmp(chararrPart, "4") == 0)) {

    MODEL_ID = 0;
  } else if (strcmp(chararrModel, "L") == 0 &&
             strcmp(chararrVersion, "1") == 0 &&
             strcmp(chararrPart, "1") == 0) {

    MODEL_ID = 1;
  } else if (strcmp(chararrModel, "L") == 0 &&
             strcmp(chararrVersion, "3") == 0 &&
             (strcmp(chararrPart, "1") == 0 || strcmp(chararrPart, "2") == 0 ||
              strcmp(chararrPart, "3") == 0)) {

    MODEL_ID = 2;
  }

  else if (strcmp(chararrModel, "O") == 0        // O= Otto
           && strcmp(chararrVersion, "1") == 0   // s zavoda
           && (strcmp(chararrPart, "5") == 0)) { // s zavoda

    MODEL_ID = 5; // MODEL_ID for OTTO
  }

  else {
    MODEL_ID = 9999;
  }
}
///////////////////////////////////////////////////////ENDSERIALNUMBER
///////////////////////////////////////////////////////ULTRASONIC
// Эхо HC-SR04 без препятствия длится ~38 мс; дольше — спад ECHO потерян
// (просадка питания от сервоприводов, сброс датчика посреди замера)
#define SONIC_TIMEOUT_MS 60
// Новый импульс не раньше: эхо прошлого импульса дало бы ложное короткое расстояние (паспорт HC-SR04)
#define SONIC_CYCLE_MS 60
// Нет ни одного достоверного замера столько мс — отдаём 255 («нет данных»), а не старое значение
#define SONIC_STALE_MS 300
// Ближе 2 см HC-SR04 не меряет: 0 и 1 — помеха
#define SONIC_MIN_CM 2

int dist = 0;
unsigned char sonicLast[3] = {0, 0, 0};
unsigned char sonicCount = 0;
unsigned long sonicValidMs = 0;
bool sonicTaken = false;
HC_SR04 sensor(PIN_SONIC_TRIG, PIN_SONIC_ECHO, ECHO_INT);

unsigned char median3(unsigned char a, unsigned char b, unsigned char c) {
  if (a > b) { unsigned char t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return a > b ? a : b;
}

int getDist() {
  if (sensor.isFinished()) {
    if (!sonicTaken) {
      sonicTaken = true;
      unsigned int range = sensor.getRange();
      if (range >= SONIC_MIN_CM) {
        sonicLast[0] = sonicLast[1];
        sonicLast[1] = sonicLast[2];
        sonicLast[2] = range;
        if (sonicCount < 3) sonicCount++;
        // Медиана трёх замеров отсекает одиночные выбросы при работе моторов
        dist = sonicCount < 3 ? range : median3(sonicLast[0], sonicLast[1], sonicLast[2]);
        sonicValidMs = millis();
      }
    }
    if (sensor.elapsedMs() >= SONIC_CYCLE_MS) {
      sonicTaken = false;
      sensor.start();
    }
  } else if (sensor.elapsedMs() > SONIC_TIMEOUT_MS) {
    // Без перезапуска замер ждал бы спада ECHO вечно, и dist застывал до перезагрузки
    sonicTaken = false;
    sensor.start();
  }
  if (millis() - sonicValidMs > SONIC_STALE_MS) {
    dist = 255;
    sonicCount = 0;
  }
  return dist;
}
////////////////////////////////////////////////////ENDULTRASONIC]
///////////////////////////////////////////////////SERVOS
#define SERVO_COUNT 6
// Шаг меню скорости, мс на градус
#define SPEED_STEP_MS 5
// Быстрее сервопривод не поворачивает (SG90/MG90S: 0,1 с на 60°). Без этого «очень быстро»
// задавало бы 1 мс на градус: цель убегала вперёд мотора, и «моторы едут» гасло до конца движения
#define SERVO_MIN_STEP_MS 2
// Моторы включаются по одному: иначе рывок всех шести в 90° при старте роняет слабое питание USB
#define SERVO_ATTACH_GAP_MS 150

struct Joint {
  Servo servo;
  int pos;
  int target;
  byte stepMs; // мс на градус по команде
  unsigned long nextMs;
};

Joint joints[SERVO_COUNT];
const byte jointPins[SERVO_COUNT] = {PIN_LEFT_FOOT, PIN_RIGHT_FOOT, PIN_LEFT_LEG, PIN_RIGHT_LEG,
                                      PIN_LEFT_HAND, PIN_RIGHT_HAND};
byte jointsAttached = 0;
unsigned long lastAttachMs = 0;

void moveJoint(byte index, byte angle, byte speed) {
  // номер мотора приходит из блока как есть: 6 и 7 писали бы за конец массива
  if (index >= SERVO_COUNT)
    return;
  joints[index].target = min(angle, 180);
  joints[index].stepMs = speed % 8 * SPEED_STEP_MS;
  joints[index].nextMs = millis();
}

bool jointsMoving() {
  for (byte n = 0; n < SERVO_COUNT; n++) {
    if (joints[n].pos != joints[n].target)
      return true;
  }
  return false;
}

void updateJoint(byte index, unsigned long now) {
  Joint &joint = joints[index];
  if (joint.pos == joint.target || (long)(now - joint.nextMs) < 0)
    return;
  joint.pos += joint.target > joint.pos ? 1 : -1;
  joint.servo.write(joint.pos);
  joint.nextMs = now + max(joint.stepMs + 1, SERVO_MIN_STEP_MS);
}

void updateJoints(unsigned long now) {
  if (jointsAttached < SERVO_COUNT && now - lastAttachMs >= SERVO_ATTACH_GAP_MS) {
    joints[jointsAttached].servo.attach(jointPins[jointsAttached]);
    jointsAttached++;
    lastAttachMs = now;
  }
  for (byte n = 0; n < SERVO_COUNT; n++)
    updateJoint(n, now);
}
///////////////////////////////////////////////////ENDSERVOS
// Второй байт ответа: бит 0 — микрофон, бит 1 — моторы ещё едут
void printSensors() {
  Serial.write('#');
  Serial.write(getDist());
  byte flags = 0;
  if (analogRead(PIN_MICROPHONE) > 100)
    flags |= 1;
  if (jointsMoving())
    flags |= 2;
  Serial.write(flags);
}

void setup() {
  for (byte n = 0; n < SERVO_COUNT; n++) {
    joints[n].servo.write(90);
    joints[n].pos = 90;
    joints[n].target = 90;
  }
  parseSerialNumber();
  sensor.begin();
  Serial.begin(SERIAL_SPEED);
  // Даём CH340/драйверу время корректно поднять линию после ресета
  delay(200);

  pinMode(PIN_R, OUTPUT);
  pinMode(PIN_G, OUTPUT);
  pinMode(PIN_B, OUTPUT);

  pinMode(PIN_MATRIX_CLK, OUTPUT);
  pinMode(PIN_MATRIX_CS, OUTPUT);
  pinMode(PIN_MATRIX_DIN, OUTPUT);

  pinMode(PIN_MICROPHONE, INPUT);
  commandState = COMMAND_STATE_WAITING_COMMAND;

  delay(50);
  Init_MAX7219();
  cleaR();
  sensor.start();
}

byte bytearrayData[8];
byte byteDataTail = 0;
byte command = 0;
unsigned long lastByteMs = 0;
// tone() занимает Timer2, а на нём ШИМ красного канала носа (пин 3): после ноты цвет возвращаем
byte noseRed = 0;
unsigned long noteEndMs = 0;
bool identificationSent = false;
unsigned long identStartMs = 0;
unsigned long lastIdentMs = 0;
const unsigned long IDENT_SPAM_WINDOW_MS = 3000;
const unsigned long IDENT_SPAM_PERIOD_MS = 300;

void sendIdentification() {
  Serial.print(F("ROBBO-"));
  if (MODEL_ID < 10000) {
    Serial.write('0');
  }
  if (MODEL_ID < 1000) {
    Serial.write('0');
  }
  if (MODEL_ID < 100) {
    Serial.write('0');
  }
  if (MODEL_ID < 10) {
    Serial.write('0');
  }
  Serial.print(MODEL_ID);
  Serial.write('-');
  Serial.print(F(FIRMWARE_VERSION));
  Serial.write('-');
  Serial.print(chararrModel);
  Serial.print('-');
  for (int f = strlen(chararrVersion); f < 5; f++) {
    Serial.write('0');
  }
  Serial.print(chararrVersion);
  Serial.print('-');
  for (int f = strlen(chararrPart); f < 5; f++) {
    Serial.write('0');
  }
  Serial.print(chararrPart);
  Serial.print('-');
  for (int f = strlen(chararrSerial); f < 20; f++) {
    Serial.write('0');
  }
  Serial.print(chararrSerial);
}
void loop() {
  unsigned long nowMs = millis();

  // Небольшая пауза после старта перед первой идентификацией,
  // чтобы загрузчик/драйвер успели «отпустить» порт.
  if (!identificationSent) {
    if (nowMs > 300) { // не шлём в самые первые 300 мс
      sendIdentification();
      identStartMs = nowMs;
      lastIdentMs = nowMs;
      identificationSent = true;
    }
  } else if (nowMs - identStartMs < IDENT_SPAM_WINDOW_MS) {
    // В течение окна спамим идентификацию, чтобы хост наверняка поймал хотя бы один пакет.
    if (nowMs - lastIdentMs >= IDENT_SPAM_PERIOD_MS) {
      sendIdentification();
      lastIdentMs = nowMs;
    }
  }
  updateJoints(nowMs);
  if (noteEndMs != 0 && (long)(nowMs - noteEndMs) >= 0) {
    noteEndMs = 0;
    analogWrite(PIN_R, noseRed);
  }
  if (commandState != COMMAND_STATE_WAITING_COMMAND && nowMs - lastByteMs > COMMAND_BYTE_TIMEOUT_MS) {
    commandState = COMMAND_STATE_WAITING_COMMAND;
    byteDataTail = 0;
  }
  if (Serial.available()) {
    byte b = Serial.read();
    lastByteMs = nowMs;
    if (commandState == COMMAND_STATE_WAITING_COMMAND) {
      switch (b) {
      case ' ': {
        sendIdentification();
        break;
      }
      case 'a': {
        command = b;
        commandState = COMMAND_STATE_WAITING_CRC;
        break;
      }
      case 'd': { // 1 led change
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }
      case 'e': { // set your picture
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }
      case 'g': { // nose colour
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }
      case 'h': { // play note
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }

      case 's': { // serv state
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }
      case 'y': { // serv state
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }
      case 'z': { // serv state
        command = b;
        commandState = COMMAND_STATE_WAITING_DATA;
        break;
      }
      }
    } else if (commandState == COMMAND_STATE_WAITING_DATA) {
      if (byteDataTail < sizeof(bytearrayData))
        bytearrayData[byteDataTail++] = b;
      switch (command) {
      case 'd': {
        if (byteDataTail > 0) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }
      case 'e': {
        if (byteDataTail > 7) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }
      case 'g': {
        if (byteDataTail > 2) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }
      case 'h': {
        if (byteDataTail > 1) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }

      case 's': {
        if (byteDataTail > 1) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }
      case 'y': {
        if (byteDataTail > 2) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }
      case 'z': {
        if (byteDataTail > 4) {
          commandState = COMMAND_STATE_WAITING_CRC;
        }
        break;
      }
      }
    } else if (commandState == COMMAND_STATE_WAITING_CRC) {
      if (b == '$') {
        switch (command) {
        case 'a': {
          printSensors();
          break;
        }
        case 'd': { // 1 led
          byte vkl = bitRead(bytearrayData[0], 0);
          byte str = bitRead(bytearrayData[0], 1) * 1 +
                     bitRead(bytearrayData[0], 2) * 2 +
                     bitRead(bytearrayData[0], 3) * 4;
          byte stolb = bitRead(bytearrayData[0], 4) * 1 +
                       bitRead(bytearrayData[0], 5) * 2 +
                       bitRead(bytearrayData[0], 6) * 4;
          bitWrite(now_led[7 - str], stolb, vkl);
          updatE();
          printSensors();
          break;
        }
        case 'e': { // set your pic
          for (i = 0; i < 8; i++)
            now_led[i] = bytearrayData[i];
          updatE();
          printSensors();
          break;
        }
        case 'g': { // nose
          noseRed = bytearrayData[0];
          analogWrite(PIN_R, noseRed); // rgb
          analogWrite(PIN_G, bytearrayData[1]); // rgb
          analogWrite(PIN_B, bytearrayData[2]); // rgb
          printSensors();
          break;
        }
        case 'h': { // note
          // хост: первый байт — младшие 8 бит частоты, во втором старший полубайт — старшие биты, младший — длительность в четвертях секунды
          unsigned int note = bytearrayData[0] + (bytearrayData[1] >> 4) * 256;
          byte dura = bytearrayData[1] % 16;
          if (dura == 0 || note == 0) {
            noTone(PIN_BUZZER);
          } else {
            tone(PIN_BUZZER, note, 250 * dura);
            noteEndMs = millis() + 250UL * dura;
          }
          printSensors();
          break;
        }
        case 's': {
          moveJoint(bytearrayData[0] % 8, bytearrayData[1], bytearrayData[0] >> 3);
          printSensors();
          break;
        }
        case 'z': {
          for (byte n = 0; n < 4; n++)
            moveJoint(n, bytearrayData[n], bytearrayData[4]);
          printSensors();
          break;
        }
        case 'y': {
          moveJoint(4, bytearrayData[0], bytearrayData[2]);
          moveJoint(5, bytearrayData[1], bytearrayData[2]);
          printSensors();
          break;
        }
        }
      }
      commandState = COMMAND_STATE_WAITING_COMMAND;
      byteDataTail = 0;
    }
  }
}
