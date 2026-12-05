#include <Joystick.h>
#include <MIDIUSB.h>
#include <Vector.h>

//// Debouncing
#define DEBOUNCE_ITERATIONS 3
#define BUTTON_DEBOUNCE_MS 5   // a button state counts only after it has been stable for this long

//// Shift reg data
#define NUMBER_OF_SHIFT_CHIPS 4
#define DATA_WIDTH NUMBER_OF_SHIFT_CHIPS * 8
#define PULSE_WIDTH_USEC 5
#define BYTES_VAL_T unsigned long

#define ENCODERS_NUM 5
#define TWO_POSITION_SWITCHES_NUM 3

//// Encoder settings
#define ENCODER_BUTTON_PRESS_TIME 28
#define SWITCH_BUTTON_PRESS_TIME 50
#define ENCODER_PUSH_BUTTON_TIME_FOR_OUTPUT_SWITCH 350
// Fast turning: each step is sent as 64 +/- (1 + n), n = earlier steps in the same direction within
// ENCODER_SPEED_TIMEFRAME ms (at most ENCODER_SPEED_VALUES_NUM). MobiFlight reports "fast" from 64 +/- 3 on,
// i.e. when 3 steps fall within the time frame. A longer time frame makes fast easier to reach.
const short ENCODER_SPEED_TIMEFRAME = 18;
const short ENCODER_SPEED_VALUES_NUM = 2;

//// Pins
#define PLOAD_PIN 13         // Connects to Parallel load pin the 165
#define CLOCK_ENABLE_PIN 10  // Connects to Clock Enable pin the 165
#define DATA_PIN 11          // Connects to the Q7 pin the 165
#define CLOCK_PIN 12         // Connects to the Clock pin the 165

#define LED1_PIN 16
#define LED2_PIN 15

#define POT1_PIN A0
#define POT2_PIN A1
#define POT3_PIN A2
#define POT4_PIN A3
#define POT5_PIN A4
#define POT6_PIN A5

#define ENC1_PIN_A 0
#define ENC1_PIN_B 4
#define ENC2_PIN_A 1
#define ENC2_PIN_B 5
#define ENC3_PIN_A 2
#define ENC3_PIN_B 6
#define ENC4_PIN_A 3
#define ENC4_PIN_B 8
#define ENC5_PIN_A 7
#define ENC5_PIN_B 9
//External Interrupts:
//3 (interrupt 0),
//2 (interrupt 1),
//0 (interrupt 2),
//1 (interrupt 3)
//7 (interrupt 4)

//// Modes
#define BUTTON_MODE_1 1
#define BUTTON_MODE_2 2
#define BUTTON_MODE_BOTH 3

#define ROTATION_LEFT 0
#define ROTATION_RIGHT 1

#define POT_MODE_ALL 0
#define POT_MODE_3 1

#define BUTTON_MODE_BIT 22
#define POT_MODE_BIT 21

#define JOY_ENABLED
#define MIDI_ENABLED

//#define DEBUG

const short JOY_0 = 0;
const short JOY_1 = 1;

BYTES_VAL_T pinValues;
BYTES_VAL_T oldPinValues;
BYTES_VAL_T lastRawPinValues;
unsigned long rawPinValuesChangedAt;

volatile boolean pinAState;

short currentButtonMode = BUTTON_MODE_1;
short currentPotMode = POT_MODE_ALL;

struct EncoderPushButton {
  short bitNum;
  short encoderIndex;
  bool active;
  unsigned int activation;
  short midiPitch;    // MIDI note sent on press, -1 = none (released with the same note even if the mode changes)
  byte midiChannel;
};

EncoderPushButton encoderPushButtons[ENCODERS_NUM] = {
  { 6, 0 },
  { 7, 1 },
  { 16, 2 },
  { 27, 3 },
  { 26, 4 }
};

struct EncoderPushButtonEvent {
  short pushButtonIndex;
  short buttonMode;
  short joyIndex;
  short buttonNumber;
  byte midiChannel;
  byte midiPitch;
  bool active;
  unsigned int activation;
};

#define JOY0_ENCODER_PUSH_BUTTONS_NUM 9
#define JOY1_ENCODER_PUSH_BUTTONS_NUM 0
EncoderPushButtonEvent encoderPushButtonsEvents[JOY0_ENCODER_PUSH_BUTTONS_NUM + JOY1_ENCODER_PUSH_BUTTONS_NUM] = {
  { 0, BUTTON_MODE_BOTH, JOY_0, 24, 10, 24 },
  { 1, BUTTON_MODE_1, JOY_0, 25, 10, 25 },
  { 2, BUTTON_MODE_1, JOY_0, 26, 10, 26 },
  { 3, BUTTON_MODE_1, JOY_0, 27, 10, 27 },
  { 4, BUTTON_MODE_1, JOY_0, 28, 10, 28 },
  { 1, BUTTON_MODE_2, JOY_0, 29, 10, 29 },
  { 2, BUTTON_MODE_2, JOY_0, 30, 10, 30 },
  { 3, BUTTON_MODE_2, JOY_0, 31, 10, 31 },
  { 4, BUTTON_MODE_2, JOY_0, 32, 10, 32 },
};

struct Button {
  short bitNum;
  short buttonMode;
  short joyIndex;
  short buttonNumber;
  byte midiChannel;
  byte midiPitch;
  bool previousState;
};

#define JOY0_BUTTONS_NUM 22
#define JOY1_BUTTONS_NUM 0
Button buttonEvents[JOY0_BUTTONS_NUM + JOY1_BUTTONS_NUM] = {
  { 2, BUTTON_MODE_BOTH, JOY_0, 6, 10, 6 },
  { 3, BUTTON_MODE_BOTH, JOY_0, 7, 10, 7 },
  { 0, BUTTON_MODE_BOTH, JOY_0, 8, 10, 8 },
  { 1, BUTTON_MODE_BOTH, JOY_0, 9, 10, 9 },
  { 4, BUTTON_MODE_1, JOY_0, 10, 10, 10 },
  { 5, BUTTON_MODE_1, JOY_0, 11, 10, 11 },
  { 12, BUTTON_MODE_1, JOY_0, 12, 10, 12 },
  { 14, BUTTON_MODE_1, JOY_0, 13, 10, 13 },
  { 13, BUTTON_MODE_1, JOY_0, 14, 10, 14 },
  { 15, BUTTON_MODE_1, JOY_0, 15, 10, 15 },
  { 19, BUTTON_MODE_1, JOY_0, 16, 10, 16 },
  { 18, BUTTON_MODE_1, JOY_0, 17, 10, 17 },
  { 23, BUTTON_MODE_BOTH, JOY_0, 18, 10, 18 },
  { 17, BUTTON_MODE_BOTH, JOY_0, 19, 10, 19 },
  { 12, BUTTON_MODE_2, JOY_0, 20, 10, 20 },
  { 13, BUTTON_MODE_2, JOY_0, 21, 10, 21 },
  { 19, BUTTON_MODE_2, JOY_0, 22, 10, 22 },
  { 18, BUTTON_MODE_2, JOY_0, 23, 10, 23 },
  { 14, BUTTON_MODE_2, JOY_0, 35, 10, 33 },
  { 15, BUTTON_MODE_2, JOY_0, 36, 10, 34 },
  { 4, BUTTON_MODE_2, JOY_0, 33, 10, 35 },
  { 5, BUTTON_MODE_2, JOY_0, 34, 10, 36 },
};

struct TwoWaySwitchButton {
  int bitNum;
  short buttonMode;
  short joyIndex;
  short buttonNumber;
  byte midiChannel;
  byte midiPitch;
  bool active;
  unsigned int activation;
  bool lastState;
};

#define JOY0_SWITCH_BUTTONS_NUM 6
#define JOY1_SWITCH_BUTTONS_NUM 0
TwoWaySwitchButton twoWaySwitchEvents[JOY0_SWITCH_BUTTONS_NUM + JOY1_SWITCH_BUTTONS_NUM] = {
  { 25, BUTTON_MODE_BOTH, JOY_0, 0, 10, 0 },
  { 24, BUTTON_MODE_BOTH, JOY_0, 1, 10, 1 },
  { 10, BUTTON_MODE_BOTH, JOY_0, 2, 10, 2 },
  { 11, BUTTON_MODE_BOTH, JOY_0, 3, 10, 3 },
  { 8, BUTTON_MODE_BOTH, JOY_0, 4, 10, 4 },
  { 9, BUTTON_MODE_BOTH, JOY_0, 5, 10, 5 },
};

struct Encoder {
  short pinA;
  short pinB;
  volatile int encCounter;
  volatile boolean lastState;
  volatile int lastCounter;
};

Encoder encoders[ENCODERS_NUM] = {
  { ENC1_PIN_A, ENC1_PIN_B },
  { ENC2_PIN_A, ENC2_PIN_B },
  { ENC3_PIN_A, ENC3_PIN_B },
  { ENC4_PIN_A, ENC4_PIN_B },
  { ENC5_PIN_A, ENC5_PIN_B },
};

struct EncoderRotationToJoy {
  short encoderIndex;
  short direction;
  bool pushButtonValue;
  short buttonMode;
  short joyIndex;
  short buttonNumber;
  volatile bool active;
  volatile unsigned int activation;
};

#define ENCODER_ROTATION_JOY_0_BUTTONS_NUM 0
#define ENCODER_ROTATION_JOY_1_BUTTONS_NUM 36
EncoderRotationToJoy encoderRotationToJoyButtons[ENCODER_ROTATION_JOY_0_BUTTONS_NUM + ENCODER_ROTATION_JOY_1_BUTTONS_NUM] = {
  { 0, ROTATION_LEFT, false, BUTTON_MODE_BOTH, JOY_1, 0 },
  { 0, ROTATION_RIGHT, false, BUTTON_MODE_BOTH, JOY_1, 1 },
  { 0, ROTATION_LEFT, true, BUTTON_MODE_BOTH, JOY_1, 2 },
  { 0, ROTATION_RIGHT, true, BUTTON_MODE_BOTH, JOY_1, 3 },
  { 1, ROTATION_LEFT, false, BUTTON_MODE_1, JOY_1, 4 },
  { 1, ROTATION_RIGHT, false, BUTTON_MODE_1, JOY_1, 5 },
  { 1, ROTATION_LEFT, true, BUTTON_MODE_1, JOY_1, 6 },
  { 1, ROTATION_RIGHT, true, BUTTON_MODE_1, JOY_1, 7 },
  { 2, ROTATION_LEFT, false, BUTTON_MODE_1, JOY_1, 8 },
  { 2, ROTATION_RIGHT, false, BUTTON_MODE_1, JOY_1, 9 },
  { 2, ROTATION_LEFT, true, BUTTON_MODE_1, JOY_1, 10 },
  { 2, ROTATION_RIGHT, true, BUTTON_MODE_1, JOY_1, 11 },
  { 3, ROTATION_LEFT, false, BUTTON_MODE_1, JOY_1, 12 },
  { 3, ROTATION_RIGHT, false, BUTTON_MODE_1, JOY_1, 13 },
  { 3, ROTATION_LEFT, true, BUTTON_MODE_1, JOY_1, 14 },
  { 3, ROTATION_RIGHT, true, BUTTON_MODE_1, JOY_1, 15 },
  { 4, ROTATION_LEFT, false, BUTTON_MODE_1, JOY_1, 16 },
  { 4, ROTATION_RIGHT, false, BUTTON_MODE_1, JOY_1, 17 },
  { 4, ROTATION_LEFT, true, BUTTON_MODE_1, JOY_1, 18 },
  { 4, ROTATION_RIGHT, true, BUTTON_MODE_1, JOY_1, 19 },
  { 1, ROTATION_LEFT, false, BUTTON_MODE_2, JOY_1, 20 },
  { 1, ROTATION_RIGHT, false, BUTTON_MODE_2, JOY_1, 21 },
  { 1, ROTATION_LEFT, true, BUTTON_MODE_2, JOY_1, 22 },
  { 1, ROTATION_RIGHT, true, BUTTON_MODE_2, JOY_1, 23 },
  { 2, ROTATION_LEFT, false, BUTTON_MODE_2, JOY_1, 24 },
  { 2, ROTATION_RIGHT, false, BUTTON_MODE_2, JOY_1, 25 },
  { 2, ROTATION_LEFT, true, BUTTON_MODE_2, JOY_1, 26 },
  { 2, ROTATION_RIGHT, true, BUTTON_MODE_2, JOY_1, 27 },
  { 3, ROTATION_LEFT, false, BUTTON_MODE_2, JOY_1, 28 },
  { 3, ROTATION_RIGHT, false, BUTTON_MODE_2, JOY_1, 29 },
  { 3, ROTATION_LEFT, true, BUTTON_MODE_2, JOY_1, 30 },
  { 3, ROTATION_RIGHT, true, BUTTON_MODE_2, JOY_1, 31 },
  { 4, ROTATION_LEFT, false, BUTTON_MODE_2, JOY_1, 32 },
  { 4, ROTATION_RIGHT, false, BUTTON_MODE_2, JOY_1, 33 },
  { 4, ROTATION_LEFT, true, BUTTON_MODE_2, JOY_1, 34 },
  { 4, ROTATION_RIGHT, true, BUTTON_MODE_2, JOY_1, 35 },
};

// MIDI: turning always sends the same control, pushed or not. Push + turn is done in MobiFlight
// (the push buttons send a real press and release). The joystick keeps its own push + turn buttons.
struct EncoderRotationToMidi {
  short encoderIndex;
  short buttonMode;
  short channel;
  short control;
};

#define ENCODER_ROTATION_MIDI_COMMANDS_NUM 9
EncoderRotationToMidi encoderRotationToMidiCommands[ENCODER_ROTATION_MIDI_COMMANDS_NUM] = {
  { 0, BUTTON_MODE_BOTH, 10, 0 },
  { 1, BUTTON_MODE_1, 10, 2 },
  { 2, BUTTON_MODE_1, 10, 4 },
  { 3, BUTTON_MODE_1, 10, 6 },
  { 4, BUTTON_MODE_1, 10, 8 },
  { 1, BUTTON_MODE_2, 10, 10 },
  { 2, BUTTON_MODE_2, 10, 12 },
  { 3, BUTTON_MODE_2, 10, 14 },
  { 4, BUTTON_MODE_2, 10, 16 },
};

struct EncoderValueHistory {
  short direction;
  unsigned int timeTriggered;
};

EncoderValueHistory encoderSpeedStorages[ENCODERS_NUM][ENCODER_SPEED_VALUES_NUM];

Vector<EncoderValueHistory> encoderSpeedHistory[ENCODERS_NUM] = {
  Vector<EncoderValueHistory>(encoderSpeedStorages[0]),
  Vector<EncoderValueHistory>(encoderSpeedStorages[1]),
  Vector<EncoderValueHistory>(encoderSpeedStorages[2]),
  Vector<EncoderValueHistory>(encoderSpeedStorages[3]),
  Vector<EncoderValueHistory>(encoderSpeedStorages[4]),
};

int oldAxisXValue = -1;
int oldAxisYValue = -1;
int oldAxisZValue = -1;
int oldAxisRxValue = -1;
int oldAxisRyValue = -1;
int oldAxisRzValue = -1;
short oldAxisXMidiValue = -1;
short oldAxisYMidiValue = -1;
short oldAxisZMidiValue = -1;
short oldAxisRxMidiValue = -1;
short oldAxisRyMidiValue = -1;
short oldAxisRzMidiValue = -1;

int axisDebounceCounter = 0;
int axisXLastValues[DEBOUNCE_ITERATIONS];
int axisYLastValues[DEBOUNCE_ITERATIONS];
int axisZLastValues[DEBOUNCE_ITERATIONS];
int axisRxLastValues[DEBOUNCE_ITERATIONS];
int axisRyLastValues[DEBOUNCE_ITERATIONS];
int axisRzLastValues[DEBOUNCE_ITERATIONS];

// One joystick with all buttons. The former second joystick (JOY_1, encoder rotations) now
// follows the buttons of JOY_0: its button n is button JOY0_BUTTONS_TOTAL + n.
#define JOY0_BUTTONS_TOTAL (JOY0_BUTTONS_NUM + JOY0_SWITCH_BUTTONS_NUM + JOY0_ENCODER_PUSH_BUTTONS_NUM + ENCODER_ROTATION_JOY_0_BUTTONS_NUM)
#define JOY1_BUTTONS_TOTAL (JOY1_BUTTONS_NUM + JOY1_SWITCH_BUTTONS_NUM + JOY1_ENCODER_PUSH_BUTTONS_NUM + ENCODER_ROTATION_JOY_1_BUTTONS_NUM)

Joystick_ Joystick(0x04, JOYSTICK_TYPE_JOYSTICK, JOY0_BUTTONS_TOTAL + JOY1_BUTTONS_TOTAL, 0, true, true, true, true, true, true, false, false, false, false, false);

void setJoystickButton(short joyIndex, short buttonNumber, bool value) {
  Joystick.setButton(joyIndex == JOY_1 ? JOY0_BUTTONS_TOTAL + buttonNumber : buttonNumber, value);
}

BYTES_VAL_T readShiftRegs() {
  long bitVal;
  BYTES_VAL_T bytesVal = 0;

  /* Trigger a parallel Load to latch the state of the data lines,
  */
  digitalWrite(CLOCK_ENABLE_PIN, HIGH);
  digitalWrite(PLOAD_PIN, LOW);
  delayMicroseconds(PULSE_WIDTH_USEC);
  digitalWrite(PLOAD_PIN, HIGH);
  digitalWrite(CLOCK_ENABLE_PIN, LOW);

  /* Loop to read each bit value from the serial out line
     of the SN74HC165N.
  */
  for (int i = 0; i < DATA_WIDTH; i++) {
    bitVal = digitalRead(DATA_PIN);

    /* Set the corresponding bit in bytesVal.
    */
    bytesVal |= (bitVal << ((DATA_WIDTH - 1) - i));

    /* Pulse the Clock (rising edge shifts the next bit).
    */
    digitalWrite(CLOCK_PIN, HIGH);
    delayMicroseconds(PULSE_WIDTH_USEC);
    digitalWrite(CLOCK_PIN, LOW);
  }

  return (bytesVal);
}


void displayPinValues() {
#ifdef DEBUG
  return;
  Serial.print("Pin States:\r\n");

  for (int i = 0; i < DATA_WIDTH; i++) {
    Serial.print("  Pin-");
    Serial.print(i);
    Serial.print(": ");

    if ((pinValues >> i) & 1)
      Serial.print("HIGH");
    else
      Serial.print("LOW");

    Serial.print("\r\n");
  }

  Serial.print("\r\n");
#endif
}

void setup() {
#ifdef DEBUG
  Serial.begin(9600);
#endif

  pinMode(ENC1_PIN_A, INPUT_PULLUP);
  pinMode(ENC1_PIN_B, INPUT_PULLUP);
  pinMode(ENC2_PIN_A, INPUT_PULLUP);
  pinMode(ENC2_PIN_B, INPUT_PULLUP);
  pinMode(ENC3_PIN_A, INPUT_PULLUP);
  pinMode(ENC3_PIN_B, INPUT_PULLUP);
  pinMode(ENC4_PIN_A, INPUT_PULLUP);
  pinMode(ENC4_PIN_B, INPUT_PULLUP);
  pinMode(ENC5_PIN_A, INPUT_PULLUP);
  pinMode(ENC5_PIN_B, INPUT_PULLUP);

  pinMode(POT1_PIN, INPUT);
  pinMode(POT2_PIN, INPUT);
  pinMode(POT3_PIN, INPUT);
  pinMode(POT4_PIN, INPUT);
  pinMode(POT5_PIN, INPUT);
  pinMode(POT6_PIN, INPUT);

  pinMode(LED1_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);

  pinMode(PLOAD_PIN, OUTPUT);
  pinMode(CLOCK_ENABLE_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(DATA_PIN, INPUT);

  digitalWrite(CLOCK_PIN, LOW);
  digitalWrite(PLOAD_PIN, HIGH);

  /* Read in and display the pin states at startup.
  */
  pinValues = readShiftRegs();
  displayPinValues();
  oldPinValues = pinValues;
  lastRawPinValues = pinValues;
  rawPinValuesChangedAt = millis();

  for (short i = 0; i < ENCODERS_NUM; i++) {
    encoderPushButtons[i].midiPitch = -1;
  }

  Joystick.begin();

  processButtonMode();
  processPotMode();
  processLeds();
  processButtons();

  attachInterrupt(2, processEncoder1, CHANGE);
  attachInterrupt(3, processEncoder2, CHANGE);
  attachInterrupt(1, processEncoder3, CHANGE);
  attachInterrupt(0, processEncoder4, CHANGE);
  attachInterrupt(4, processEncoder5, CHANGE);
}

void loop() {
  /* Read the state of all zones. A change is taken over only when the inputs have
     been stable for BUTTON_DEBOUNCE_MS, so a bouncing contact gives one press, not several.
  */
  BYTES_VAL_T rawPinValues = readShiftRegs();
  if (rawPinValues != lastRawPinValues) {
    lastRawPinValues = rawPinValues;
    rawPinValuesChangedAt = millis();
  }

  if (rawPinValues != oldPinValues && millis() - rawPinValuesChangedAt >= BUTTON_DEBOUNCE_MS) {
    pinValues = rawPinValues;
    displayPinValues();

    processButtonMode();
    processPotMode();
    processLeds();
    processButtons();

    oldPinValues = pinValues;
  }

  processPots();
  deactivateEncoderButtons();
  deactivateSwitchButtons();
  deactivateEncoderPushButtons();
  cleanEncoderHistories();

  MidiUSB.flush();

  // Joystick1.sendState();
  // Joystick2.sendState();
}

void processButtons() {
  for (int i = 0; i < JOY0_BUTTONS_NUM + JOY1_BUTTONS_NUM; i++) {
    bool state = ((currentButtonMode & buttonEvents[i].buttonMode) == currentButtonMode) && ((pinValues >> buttonEvents[i].bitNum) & 1);

    if (state != buttonEvents[i].previousState) {
      setJoystickButton(buttonEvents[i].joyIndex, buttonEvents[i].buttonNumber, state);

      if (state) {
        noteOn(buttonEvents[i].midiChannel, buttonEvents[i].midiPitch, 127);
      } else {
        noteOff(buttonEvents[i].midiChannel, buttonEvents[i].midiPitch, 0);
      }

      buttonEvents[i].previousState = state;
    }
  }

  for (int i = 0; i < JOY0_SWITCH_BUTTONS_NUM + JOY1_SWITCH_BUTTONS_NUM; i++) {
    bool state = ((currentButtonMode & twoWaySwitchEvents[i].buttonMode) == currentButtonMode) && ((pinValues >> twoWaySwitchEvents[i].bitNum) & 1);
    if (state) {
      if (!twoWaySwitchEvents[i].lastState) {
        setJoystickButton(twoWaySwitchEvents[i].joyIndex, twoWaySwitchEvents[i].buttonNumber, state);

        noteOn(twoWaySwitchEvents[i].midiChannel, twoWaySwitchEvents[i].midiPitch, 127);

        twoWaySwitchEvents[i].active = true;
        twoWaySwitchEvents[i].activation = (unsigned int)millis();
        twoWaySwitchEvents[i].lastState = true;
      }
    } else {
      twoWaySwitchEvents[i].lastState = false;
    }
  }

  for (short i = 0; i < ENCODERS_NUM; i++) {
    bool isActive = (pinValues >> encoderPushButtons[i].bitNum) & 1;
    if (isActive) {
      if (!encoderPushButtons[i].active) {
        // activation is also changed by the encoder interrupt, so it is written and read with interrupts off
        noInterrupts();
        encoderPushButtons[i].activation = (unsigned int)millis();
        encoderPushButtons[i].active = true;
        interrupts();
        pressEncoderPushButtonMidi(i);
      }
    } else {
      if (encoderPushButtons[i].active) {
        noInterrupts();
        unsigned int activation = encoderPushButtons[i].activation;
        interrupts();

        if ((unsigned int)millis() - activation <= ENCODER_PUSH_BUTTON_TIME_FOR_OUTPUT_SWITCH) {
          activateEncoderPushButton(i);
        }

        releaseEncoderPushButtonMidi(i);
        encoderPushButtons[i].active = false;
      }
    }
  }
}

// MIDI: real press and release, sent right away. The note of the mode active at the press is
// remembered, so the release goes to the same note even if the mode switch moved meanwhile.
void pressEncoderPushButtonMidi(short pushButtonIndex) {
  for (short i = 0; i < JOY0_ENCODER_PUSH_BUTTONS_NUM + JOY1_ENCODER_PUSH_BUTTONS_NUM; i++) {
    if (encoderPushButtonsEvents[i].pushButtonIndex == pushButtonIndex && (currentButtonMode & encoderPushButtonsEvents[i].buttonMode) == currentButtonMode) {
      noteOn(encoderPushButtonsEvents[i].midiChannel, encoderPushButtonsEvents[i].midiPitch, 127);
      encoderPushButtons[pushButtonIndex].midiPitch = encoderPushButtonsEvents[i].midiPitch;
      encoderPushButtons[pushButtonIndex].midiChannel = encoderPushButtonsEvents[i].midiChannel;
      return;
    }
  }
}

void releaseEncoderPushButtonMidi(short pushButtonIndex) {
  if (encoderPushButtons[pushButtonIndex].midiPitch < 0) return;

  noteOff(encoderPushButtons[pushButtonIndex].midiChannel, encoderPushButtons[pushButtonIndex].midiPitch, 0);
  encoderPushButtons[pushButtonIndex].midiPitch = -1;
}

// Joystick: a short press (no rotation) gives a short button pulse, as before.
void activateEncoderPushButton(short pushButtonIndex) {
  for (short i = 0; i < JOY0_ENCODER_PUSH_BUTTONS_NUM + JOY1_ENCODER_PUSH_BUTTONS_NUM; i++) {
    if (encoderPushButtonsEvents[i].pushButtonIndex == pushButtonIndex && (currentButtonMode & encoderPushButtonsEvents[i].buttonMode) == currentButtonMode) {
      setJoystickButton(encoderPushButtonsEvents[i].joyIndex, encoderPushButtonsEvents[i].buttonNumber, true);

      encoderPushButtonsEvents[i].active = true;
      encoderPushButtonsEvents[i].activation = (unsigned int)millis();
    }
  }
}

void processButtonMode() {
  if ((pinValues >> BUTTON_MODE_BIT) & 1) {
    currentButtonMode = BUTTON_MODE_2;
  } else {
    currentButtonMode = BUTTON_MODE_1;
  }
}

void processPotMode() {
  if ((pinValues >> POT_MODE_BIT) & 1) {
    currentPotMode = POT_MODE_3;
  } else {
    currentPotMode = POT_MODE_ALL;
  }
}

void processLeds() {
  if (currentButtonMode == BUTTON_MODE_1) {
    digitalWrite(LED1_PIN, HIGH);
    digitalWrite(LED2_PIN, LOW);
  } else {
    digitalWrite(LED1_PIN, LOW);
    digitalWrite(LED2_PIN, HIGH);
  }
}

void processPots() {
  int axisXValue = analogRead(POT1_PIN);
  int axisYValue = currentPotMode == POT_MODE_ALL ? analogRead(POT2_PIN) : analogRead(POT4_PIN);
  int axisZValue = currentPotMode == POT_MODE_ALL ? analogRead(POT3_PIN) : analogRead(POT2_PIN);
  int axisRxValue = currentPotMode == POT_MODE_ALL ? analogRead(POT4_PIN) : analogRead(POT5_PIN);
  int axisRyValue = currentPotMode == POT_MODE_ALL ? analogRead(POT5_PIN) : analogRead(POT3_PIN);
  int axisRzValue = analogRead(POT6_PIN);

  axisXLastValues[axisDebounceCounter] = axisXValue;
  axisYLastValues[axisDebounceCounter] = axisYValue;
  axisZLastValues[axisDebounceCounter] = axisZValue;
  axisRxLastValues[axisDebounceCounter] = axisRxValue;
  axisRyLastValues[axisDebounceCounter] = axisRyValue;
  axisRzLastValues[axisDebounceCounter] = axisRzValue;

  axisDebounceCounter++;

  short midiValue;
  if (axisDebounceCounter == DEBOUNCE_ITERATIONS) {
    axisXValue = getAverage(axisXLastValues, DEBOUNCE_ITERATIONS);
    if (axisXValue != oldAxisXValue) {
      Joystick.setXAxis(axisXValue);

      short midiValue = map(axisXValue, 0, 1023, 0, 127);
      if (midiValue != oldAxisXMidiValue) {
        controlChange(10, 30, midiValue);

        oldAxisXMidiValue = midiValue;
      }

      oldAxisXValue = axisXValue;

      //Serial.println(axisXValue);
    }
    axisYValue = getAverage(axisYLastValues, DEBOUNCE_ITERATIONS);
    if (axisYValue != oldAxisYValue) {
      Joystick.setYAxis(axisYValue);

      short midiValue = map(axisYValue, 0, 1023, 0, 127);
      if (midiValue != oldAxisYMidiValue) {
        controlChange(10, 31, midiValue);

        oldAxisYMidiValue = midiValue;
      }

      oldAxisYValue = axisYValue;
    }
    axisZValue = getAverage(axisZLastValues, DEBOUNCE_ITERATIONS);
    if (axisZValue != oldAxisZValue) {
      Joystick.setZAxis(axisZValue);

      short midiValue = map(axisZValue, 0, 1023, 0, 127);
      if (midiValue != oldAxisZMidiValue) {
        controlChange(10, 32, midiValue);

        oldAxisZMidiValue = midiValue;
      }

      oldAxisZValue = axisZValue;
    }
    axisRxValue = getAverage(axisRxLastValues, DEBOUNCE_ITERATIONS);
    if (axisRxValue != oldAxisRxValue) {
      Joystick.setRxAxis(axisRxValue);

      short midiValue = map(axisRxValue, 0, 1023, 0, 127);
      if (midiValue != oldAxisRxMidiValue) {
        controlChange(10, 33, midiValue);

        oldAxisRxMidiValue = midiValue;
      }

      oldAxisRxValue = axisRxValue;
    }
    axisRyValue = getAverage(axisRyLastValues, DEBOUNCE_ITERATIONS);
    if (axisRyValue != oldAxisRyValue) {
      Joystick.setRyAxis(axisRyValue);

      short midiValue = map(axisRyValue, 0, 1023, 0, 127);
      if (midiValue != oldAxisRyMidiValue) {
        controlChange(10, 34, midiValue);

        oldAxisRyMidiValue = midiValue;
      }

      oldAxisRyValue = axisRyValue;
    }
    axisRzValue = getAverage(axisRzLastValues, DEBOUNCE_ITERATIONS);
    if (axisRzValue != oldAxisRzValue) {
      Joystick.setRzAxis(axisRzValue);

      short midiValue = map(axisRzValue, 0, 1023, 0, 127);
      if (midiValue != oldAxisRzMidiValue) {
        controlChange(10, 35, midiValue);

        oldAxisRzMidiValue = midiValue;
      }

      oldAxisRzValue = axisRzValue;
    }

    axisDebounceCounter = 0;
  }
}

int getAverage(int arr[], int size) {
  int i, sum = 0;
  float avg;

  for (i = 0; i < size; ++i) {
    sum += arr[i];
  }
  avg = float(sum) / size;

  return round(avg);
}

void processEncoder1() {
  processEncoderInterrupt(0);
}
void processEncoder2() {
  processEncoderInterrupt(1);
}
void processEncoder3() {
  processEncoderInterrupt(2);
}
void processEncoder4() {
  processEncoderInterrupt(3);
}
void processEncoder5() {
  processEncoderInterrupt(4);
}

void processEncoderInterrupt(int index) {
  pinAState = digitalRead(encoders[index].pinA);
  if (pinAState != encoders[index].lastState) {
    bool pinBState = digitalRead(encoders[index].pinB);
    encoders[index].encCounter += (pinBState != pinAState) ? 1 : -1;
  }

  encoders[index].lastState = pinAState;

  int diff = encoders[index].encCounter - encoders[index].lastCounter;

  if (diff == 2) {
    processEncoderRotation(index, ROTATION_RIGHT);
  } else if (diff == -2) {
    processEncoderRotation(index, ROTATION_LEFT);
  }

  if (diff == 2 || diff == -2 || pinAState == HIGH) {
    encoders[index].lastCounter = encoders[index].encCounter = 0;
  }
}

void processEncoderRotation(short encoderIndex, short rotation) {
  for (int i = 0; i < ENCODER_ROTATION_JOY_0_BUTTONS_NUM + ENCODER_ROTATION_JOY_1_BUTTONS_NUM; i++) {
    if (encoderRotationToJoyButtons[i].encoderIndex == encoderIndex && encoderRotationToJoyButtons[i].direction == rotation && encoderRotationToJoyButtons[i].pushButtonValue == encoderPushButtons[encoderIndex].active && (currentButtonMode & encoderRotationToJoyButtons[i].buttonMode) == currentButtonMode) {
      if (!encoderRotationToJoyButtons[i].active) {
        setJoystickButton(encoderRotationToJoyButtons[i].joyIndex, encoderRotationToJoyButtons[i].buttonNumber, 1);
        encoderRotationToJoyButtons[i].active = true;
        encoderRotationToJoyButtons[i].activation = (unsigned int)millis();
      }
    }
  }

  for (int i = 0; i < ENCODER_ROTATION_MIDI_COMMANDS_NUM; i++) {
    if (encoderRotationToMidiCommands[i].encoderIndex == encoderIndex && (currentButtonMode & encoderRotationToMidiCommands[i].buttonMode) == currentButtonMode) {
      controlChange(encoderRotationToMidiCommands[i].channel, encoderRotationToMidiCommands[i].control, calculateEncoderVelocity(encoderIndex, rotation));

      MidiUSB.flush();

      addEncoderHistoryValue(encoderIndex, rotation);
    }
  }

  // if encoder was rotated push button should not be activated
  encoderPushButtons[encoderIndex].activation = encoderPushButtons[encoderIndex].activation - ENCODER_PUSH_BUTTON_TIME_FOR_OUTPUT_SWITCH;
}

void deactivateEncoderButtons() {
  for (int i = 0; i < ENCODER_ROTATION_JOY_0_BUTTONS_NUM + ENCODER_ROTATION_JOY_1_BUTTONS_NUM; i++) {
    if (encoderRotationToJoyButtons[i].active && (unsigned int)millis() - encoderRotationToJoyButtons[i].activation >= ENCODER_BUTTON_PRESS_TIME) {
      setJoystickButton(encoderRotationToJoyButtons[i].joyIndex, encoderRotationToJoyButtons[i].buttonNumber, 0);
      encoderRotationToJoyButtons[i].active = false;
    }
  }
}

void deactivateSwitchButtons() {
  for (int i = 0; i < JOY0_SWITCH_BUTTONS_NUM + JOY1_SWITCH_BUTTONS_NUM; i++) {
    if (twoWaySwitchEvents[i].active && (unsigned int)millis() - twoWaySwitchEvents[i].activation >= SWITCH_BUTTON_PRESS_TIME) {
      setJoystickButton(twoWaySwitchEvents[i].joyIndex, twoWaySwitchEvents[i].buttonNumber, 0);

      noteOff(twoWaySwitchEvents[i].midiChannel, twoWaySwitchEvents[i].midiPitch, 0);

      twoWaySwitchEvents[i].active = false;
    }
  }
}

void deactivateEncoderPushButtons() {
  for (int i = 0; i < JOY0_ENCODER_PUSH_BUTTONS_NUM + JOY1_ENCODER_PUSH_BUTTONS_NUM; i++) {
    if (encoderPushButtonsEvents[i].active && (unsigned int)millis() - encoderPushButtonsEvents[i].activation >= SWITCH_BUTTON_PRESS_TIME) {
      setJoystickButton(encoderPushButtonsEvents[i].joyIndex, encoderPushButtonsEvents[i].buttonNumber, 0);

      encoderPushButtonsEvents[i].active = false;
    }
  }
}

void addEncoderHistoryValue(short encoderIndex, short direction) {
  if (encoderSpeedHistory[encoderIndex].size() == encoderSpeedHistory[encoderIndex].max_size()) {
    encoderSpeedHistory[encoderIndex].remove(0);
  }

  encoderSpeedHistory[encoderIndex].push_back({ direction, millis() });
}

void cleanEncoderHistories() {
  unsigned int now = millis();

  // the encoder interrupt adds to these histories, so they are changed here with interrupts off
  noInterrupts();
  for (short i = 0; i < ENCODERS_NUM; i++) {
    while (encoderSpeedHistory[i].size() > 0 && now - encoderSpeedHistory[i].at(0).timeTriggered > ENCODER_SPEED_TIMEFRAME) {
      encoderSpeedHistory[i].remove(0);
    }
  }
  interrupts();
}

short calculateEncoderVelocity(short encoderIndex, short direction) {
  unsigned int now = millis();

#ifdef DEBUG
  Serial.print("Size ");
  Serial.print(encoderSpeedHistory[encoderIndex].size());
  Serial.print(" Clicks counter ");
#endif

  short clicksCounter = 0;
  for (short i = encoderSpeedHistory[encoderIndex].size() - 1; i >= 0; i--) {
    if (encoderSpeedHistory[encoderIndex].at(i).direction != direction) {
      break;
    }
    if (now - encoderSpeedHistory[encoderIndex].at(i).timeTriggered > ENCODER_SPEED_TIMEFRAME) {
      break;
    }

    clicksCounter++;
  }

#ifdef DEBUG
  Serial.print(clicksCounter);
  Serial.print(" Velocity ");
  Serial.println(direction ? 65 + clicksCounter : 63 - clicksCounter);
#endif

  return direction ? 65 + clicksCounter : 63 - clicksCounter;
}

// Arduino MIDI functions MIDIUSB Library
void noteOn(byte channel, byte pitch, byte velocity) {
  midiEventPacket_t noteOn = { 0x09, 0x90 | channel, pitch, velocity };
  MidiUSB.sendMIDI(noteOn);
}

void noteOff(byte channel, byte pitch, byte velocity) {
  midiEventPacket_t noteOff = { 0x08, 0x80 | channel, pitch, velocity };
  MidiUSB.sendMIDI(noteOff);
}

void controlChange(byte channel, byte control, byte value) {
  midiEventPacket_t event = { 0x0B, 0xB0 | channel, control, value };
  MidiUSB.sendMIDI(event);
}
