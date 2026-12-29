#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SPI.h>
#include "Solder.h"

// Pin defines
#define PHASE_A     (PINC & 1<<PC1)
#define PHASE_B     (PINC & 1<<PC2)
#define ENC_PUSHED  ((PIND & 1<<PD3) == 0)
#define HEAT_ON     PORTD |= (1<<PD5)
#define HEAT_OFF    PORTD &= ~(1<<PD5)
#define IRON_DEC    !(PIND & (1<< PD6))
#define TOOLCHANGE_DEC !(PIND & (1<<PD7))
#define HEAT_PIN 5
#define IRON_DEC_PIN 6
#define ZERO_DEC_PIN 2
#define ENC_PUSH_PIN 3
#define ENC_A_PIN A1
#define ENC_B_PIN A2
#define MOSI_PIN 11
#define MISO_PIN 12
#define SCLK_PIN 13
#define CS_PIN 10
#define TOOLCHANGE_PIN 7

#define DEBUG


// Sleept time is created with the 100hz interruptsignal from mains so 100 ticks are 1 sec
// 10 min = 10 x 60 x 100
#define SLEEP_TIME ((unsigned long) 60000)
#define MAX_TEMP 400
#define T_SETTLE 25
#define T_MAX_HEAT 24
#define ESUM_MAX 750
#define ENC_PUSH_TIME1 10
#define ENC_PUSH_TIME2 100
#define TC_TIME 5
#define TOOL_CHANGE_LOCK_DELAY 50

#define KI  7// shift div

// Safety defines
#define INT16T_MAX 32767
// Heater is forced off if no zero crossing was seen for this many Timer2 ticks (~1ms each, normal spacing is 10ms)
#define ZERO_CROSS_TIMEOUT 50
// Sensor check: while heating the tip has to reach this temperature within SENSOR_CHECK_TIME (ms)
#define SENSOR_CHECK_TEMP 100
#define SENSOR_CHECK_TIME 5000
#define ENC_DELTA_MAX 255
#define ENC_DELTA_MIN -255

// IS(!) power of 2 -> 4 = 2^4 samples
#define AVERAGEING_SAMPLES 2


// Set the LCD address to 0x3F for a 16 chars and 2 line display (0x27 for Jonas)
LiquidCrystal_I2C lcd(0x27, 16, 2);

Solder solder( &lcd );

//Var for ISR
volatile uint8_t enc_last = PHASE_A;
volatile int16_t enc_delta = 0;
volatile uint8_t encPush = 0;
volatile int8_t last = 0;
volatile int16_t mainsCycles = 0;
volatile uint8_t switchOn = 0;
volatile uint8_t refreshDisplay = 1;
volatile uint8_t tc_counter = 0;
volatile uint8_t tc_detected = 0;
volatile int16_t ironToolChangeCycleCnt = 0;
volatile uint8_t zeroCrossTimer = 0;
volatile uint8_t zeroCrossLost = 0;
unsigned long sensorLastOk = 0;

/* Error Codes:
   0b00000001 - Uknown Error
   0b00000010 - Overheated!
   0b00000100 - No Tool Detectable
   0b00001000 - Temperature does not rise while heating (latched until restart)
   0b00010000 - Zero crossing signal lost
   0b01000000 - MAX31855 Open Circuit
   0b10000000 - MAX31855 Negative Temperature
*/
volatile uint8_t g_errorCode = 0;
#define ERROR_CODE_NEG_TEMP 0x80
#define ERROR_CODE_ZEROCROSS 0x10
#define ERROR_CODE_SENSOR 0x08
#define ERROR_CODE_NOTOOL 0x04
#define ERROR_CODE_OVERHEAT 0x02
#define ERROR_CODE_UNKOWN 0x01

/* Source: https://www.mikrocontroller.net/articles/Drehgeber
    Debounced ISR Encoder

*/
// Dekodertabelle für wackeligen Rastpunkt
// halbe Auflösung
const int8_t enc_table[16] PROGMEM = {0, 0, -1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, -1, 0, 0};
// Dekodertabelle für normale Drehgeber
// volle Auflösung
//const int8_t table[16] PROGMEM = {0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};


//global var
int sel = 0;
volatile uint16_t tipTempIs = 0;
uint16_t tipTempSet = 0;
uint16_t tipTempSetStore = 0;
int16_t heatTime = 0;
unsigned long long mainsCyclesCnt = 0;
int16_t esum = 0;
uint8_t tempReached = 0;
uint8_t ironIsInStand = 0;
uint8_t ironToolChange = 0;

uint16_t eeTipTempSet EEMEM = 350;

//func prototyps
//void encPushInterrupt(void);
void zeroCrossingInterrupt(void);
uint16_t readTempSens(void);
uint16_t readTempSensAveraged(void);
int16_t calculateHeatTime(void);
void safetyShutdown(void);
uint8_t sensorCheckFailed(void);
void displayErrorCode(void);
int16_t encode_read2( void );
void updateTipTempSet_EE (uint16_t val);
uint16_t readTipTempSet_EE();

void setup()
{
  Wire.setClock(400000);
  //encoder Pins
  pinMode(ENC_PUSH_PIN, INPUT_PULLUP);
  pinMode(ENC_A_PIN, INPUT_PULLUP);
  pinMode(ENC_B_PIN, INPUT_PULLUP);
  //Iron Pins
  pinMode(HEAT_PIN, OUTPUT);
  pinMode(IRON_DEC_PIN, INPUT);
  pinMode(ZERO_DEC_PIN, INPUT);
  pinMode(TOOLCHANGE_PIN, INPUT_PULLUP);
  digitalWrite(HEAT_PIN, LOW);
  //SPI
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  SPI.begin();
  delay(200);
  tipTempIs = (readTempSens() >> 2);
  HEAT_OFF;
#ifdef DEBUG
  //Serial for Debug
  Serial.begin(38400);
#endif
  // initialize the LCD
  lcd.begin();
  lcd.backlight();
  solder.showDisplay(tipTempSet, tipTempIs);
  delay(100);
  // Pin change Interrupt Encoder
  cli();
  // PCICR = (1 << PCIE1);
  // PCMSK1 = (1 << PCINT9) | (1 << PCINT10);
  //Timer 1 display refresh
  TCCR1A = 0x00;
  TCCR1B = (1 << CS12) | (1 << CS10);
  TCCR1C = 0x00;
  TIMSK1 = (1 << OCIE1A);
  // for 0.25s -> 4Hz
  OCR1AH = 0x0F;
  OCR1AL = 0x42;
  TCNT1 = 0;

  // Timer 2 for encoder debouncing
  TCCR2A = (1 << WGM21);  // CTC mode
  TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);
  TCNT2 = 0;
  TIMSK2 = (1 << OCIE2A);
  OCR2A = 0x0F; // ~ 1ms
  sei();
  //ISR INT0/INT1
  attachInterrupt(digitalPinToInterrupt(ZERO_DEC_PIN), zeroCrossingInterrupt, RISING);
  //attachInterrupt(digitalPinToInterrupt(ENC_PUSH_PIN), encPushInterrupt, FALLING);
#ifdef DEBUG
  Serial.println("Start up");
#endif

  // Check EEPROM for wrong settings
  if (readTipTempSet_EE() > 400) {
    updateTipTempSet_EE(350);
  }
}

void loop()
{
  // Without zero crossing nothing is timed anymore (heater is already forced off in Timer2 ISR)
  if (zeroCrossLost) {
    safetyShutdown();
    if ((g_errorCode & ERROR_CODE_ZEROCROSS) == 0) {
      g_errorCode |= ERROR_CODE_ZEROCROSS;
      displayErrorCode();
    }
  } else if (g_errorCode & ERROR_CODE_ZEROCROSS) {
    // Signal is back, heater stays off until switched on by the user
    g_errorCode &= ~ERROR_CODE_ZEROCROSS;
    solder.showDisplay(tipTempSet, tipTempIs);
  }

  // At 0 turn off heater
  if (mainsCycles >= 0) {
    HEAT_OFF;
  }

  // Wait for T_SETTLE more mains cycles to get an undisturbed reading
  if (mainsCycles > T_SETTLE) {
    noInterrupts();
    mainsCyclesCnt += mainsCycles;
    mainsCycles = 0;
    tipTempIs = readTempSensAveraged();

    if ((tipTempIs > MAX_TEMP + 20) && (( g_errorCode & ERROR_CODE_NOTOOL) == 0 )) {
      g_errorCode |= ERROR_CODE_OVERHEAT;
    } else {
      g_errorCode &= ~ERROR_CODE_OVERHEAT;
    }

    if (sensorCheckFailed()) {
      g_errorCode |= ERROR_CODE_SENSOR; // never cleared, needs a restart
    }
    if (g_errorCode & ERROR_CODE_SENSOR) {
      safetyShutdown();
    }

    // If error, power down immediatelly
    if (g_errorCode) {
      HEAT_OFF;
      switchOn = 0;
      tipTempSet = 0;
      // Now we got enough time to display error
      displayErrorCode();
    }

    if ( tipTempSet == 0) {
      HEAT_OFF; // Nothing todo
      switchOn = 0;
    } else {
      // PID-Regulation using global variables
      heatTime = calculateHeatTime();

      // deactivate interrupts during mainCycles Update
      // set Heating
      if (heatTime > 0) {
        heatTime += 1;  // Add one as 1 is subtracted at first switch on
        mainsCycles = - heatTime;
        mainsCyclesCnt += - mainsCycles;
        switchOn = 1; //HEAT ON in ISR
      } else {
        mainsCycles = heatTime;
        mainsCyclesCnt += - mainsCycles;
        HEAT_OFF;
      }
      interrupts();
#ifdef DEBUG
      Serial.print(heatTime);
      Serial.print(" ");
      Serial.print(esum);
      Serial.print(" ");
      Serial.println(tipTempIs);
#endif
    }

  }

  //encoder rotate
  int16_t l_enc_delta = encode_read2();

  // Set temperature is locked during tool change
  if ((l_enc_delta != 0) && (ironToolChange == 0)) {
    if (ironIsInStand) {
      if (l_enc_delta > 0) {
        if ((tipTempSetStore + 5) < MAX_TEMP + 1) {
          tipTempSetStore += 5;
        }
      }
      else {
        if ( (tipTempSetStore - 5) < MAX_TEMP + 1) {
          tipTempSetStore -= 5;
          if (tipTempSetStore == 0) {
            tipTempSet = 0;
          }
        }
      }
    } else {
      if (l_enc_delta > 0) {
        if ((tipTempSet + 5) < MAX_TEMP + 1) {
          tipTempSet += 5;
          tempReached = 0;
        }
      }
      else {
        if ((tipTempSet - 5) < MAX_TEMP + 1) {
          tipTempSet -= 5;
          tempReached = 0;
        }
      }
    }
    mainsCyclesCnt = 0;
    // enc_delta = 0;
  }

  uint8_t l_encPush;
  cli();
  l_encPush = encPush;
  encPush = 0;
  sei();
  //encoder push
  if (l_encPush >= 1) {
    if (ironToolChange) {
      // Heater is off, only choose if (and how) heating resumes after the tool change
      if (tipTempSetStore > 0) {
        tipTempSetStore = 0;
      } else {
        tipTempSetStore = readTipTempSet_EE();
      }
    } else if (ironIsInStand) {
      // Disable heat even in station
      if (tipTempSetStore > 0) {
        tipTempSetStore = 0;
        tipTempSet = 0;
      }
      else {
        tipTempSetStore = 350;
      }
      solder.showDisplay(tipTempSetStore, tipTempIs);
      solder.showInStand();
    } else {
      if (tipTempSet > 0) {
        if (l_encPush == 2) {
          updateTipTempSet_EE(tipTempSet);
        }
        tipTempSet = 0;
        tempReached = 0;
      }
      else {
        tipTempSet = readTipTempSet_EE();
        tempReached = 0;
      }
      solder.showDisplay(tipTempSet, tipTempIs);
    }
    mainsCyclesCnt = 0;
    // encPush = 0;
  }

  //Stand detection
  if (IRON_DEC && (tipTempSet != 0) && (ironIsInStand == 0)) {
    tipTempSetStore = tipTempSet;
    tipTempSet = 180;
    mainsCyclesCnt = 0;
    ironIsInStand = 1;
  } else {
    //restore previous tempSet
    if ((IRON_DEC == 0) && (ironIsInStand == 1 )) {
      tipTempSet = tipTempSetStore;
      tipTempSetStore = 0;
      ironIsInStand = 0;
      tempReached = 0;
      mainsCyclesCnt = 0;
      solder.showDisplay(tipTempSet, tipTempIs);
    }
  }

  //Tool Change detection
  if (((tc_detected) && (tipTempSet != 0) && (ironIsInStand == 0)) || (ironToolChange)) {
    switchOn = 0; // first, otherwise the ISR could switch on again after HEAT_OFF
    HEAT_OFF;
    if (tc_detected) ironToolChangeCycleCnt =  TOOL_CHANGE_LOCK_DELAY;
    //first detection -> else after first detection
    if ((tc_detected) && (ironToolChange == 0)) {
      tipTempSetStore = tipTempSet;
      tipTempSet = 0;
      solder.showToolChange();
      ironToolChange = 1;
    } else {
      // If Delay Expired return to normal operation on next loop
      if((tc_detected == 0)&& (ironToolChangeCycleCnt < 0) && ((g_errorCode & ERROR_CODE_NOTOOL)== 0)){
        
        tipTempSet = tipTempSetStore;
        tipTempSetStore = 0;
        tempReached = 0;
        ironToolChangeCycleCnt = 0;
        mainsCyclesCnt = 0; //reset sleeptimer
        
        ironToolChange = 0;
        solder.showDisplay(tipTempSet, tipTempIs);
      } 
    }
  }

  //SLEEP if not used
  if ( (mainsCyclesCnt > SLEEP_TIME) && (tipTempSet != 0)) {
    tipTempSet = 0;
    tipTempSetStore = 0;
    tempReached = 0;
    ironIsInStand = 0;
    solder.showSleep();
  }

  //Display Update for in Stand and not
  if ( refreshDisplay ) {
    if (ironIsInStand) {
      //update Temperatures but Set Temp is tipTempSetStore
      solder.updateTemperature(tipTempSetStore, tipTempIs);
      solder.showInStand();
    } else if (ironToolChange) {
      // Set Temp is the one used after the tool change
      solder.updateTemperature(tipTempSetStore, tipTempIs);
    } else {
      //update Temperatures
      solder.updateTemperature(tipTempSet, tipTempIs);
    }
    refreshDisplay = 0;
  }

}

ISR(TIMER1_COMPA_vect) {
  refreshDisplay = 1;
  TCNT1 = 0;
}

ISR(TIMER2_COMPA_vect) {
  // check if Pin A is HIGH and if Pin A was HIGH last interrupt
  /*
    if ( PHASE_A && enc_last) {
    // check Pin B is HIGH or LOW which gives the direction
    if ( PHASE_B && (enc_delta > ENC_DELTA_MIN) ) {
      //left
      enc_delta--;
    } else if (enc_delta < ENC_DELTA_MAX) {
      //right
      enc_delta++;
    }
    }
    enc_last = PHASE_A;
  */
  static uint8_t last = 0;         // alten Wert speichern
  int8_t newVal = 0;
  last = (last << 2)  & 0x0F;
  if (PHASE_A) last |= 2;
  if (PHASE_B) last |= 1;
  newVal = (int8_t) pgm_read_byte(&enc_table[last]);
  if ((newVal < 0)  && (enc_delta > ENC_DELTA_MIN)) {
    enc_delta += newVal;
  } else if ((newVal > 0)  && (enc_delta < ENC_DELTA_MAX)) {
    enc_delta += newVal;
  }

  // Heater must never stay on without the zero crossing signal that times it
  if (zeroCrossTimer < ZERO_CROSS_TIMEOUT) {
    zeroCrossTimer++;
  } else {
    switchOn = 0;
    HEAT_OFF;
    zeroCrossLost = 1;
  }
}

int16_t encode_read2( void )         // read two step encoders
{
  int16_t val;

  cli();
  val = enc_delta;
  enc_delta = val & 1;
  sei();
  return val >> 1;
}

void zeroCrossingInterrupt() {
  // Only increment if there can not be an overflow
  static uint8_t enc_push_counter = 0;

  zeroCrossTimer = 0;
  zeroCrossLost = 0;

  if (mainsCycles != INT16T_MAX) {
    mainsCycles++;
  }
  // Push is evaluated on release only, counter saturates while held
  if (ENC_PUSHED) {
    if (enc_push_counter < 255) enc_push_counter++;
  } else {
    if (enc_push_counter >= ENC_PUSH_TIME2) {
      encPush = 2;
    } else if (enc_push_counter >= ENC_PUSH_TIME1) {
      encPush = 1;
    }
    enc_push_counter = 0;
  }

  if (TOOLCHANGE_DEC) {
    if (tc_counter < 255) tc_counter++;
    if (tc_counter >= TC_TIME) {
      tc_detected = 1;
    } else {
      tc_detected = 0;
    }
  } else {
    if (ironToolChange && (ironToolChangeCycleCnt >= 0)) ironToolChangeCycleCnt--;
    tc_counter = 0;
    tc_detected = 0;
  }

  // Switch heating element here to minimize Switching Loss in Mosfets due to asynch switching (repeated energy dump in mosfet can lead to short failure)
  if (switchOn == 1) {
    HEAT_ON;
    switchOn = 0;
  }
  if (mainsCycles >= 0) {
    HEAT_OFF;
  }
}
/*
  void encPushInterrupt() {
  if ((encPush == 0)
  encPush += 1;
  }
*/

// Heater off and forget all set temperatures, so nothing can resume heating
void safetyShutdown(void) {
  switchOn = 0; // first, otherwise the ISR could switch on again after HEAT_OFF
  HEAT_OFF;
  tipTempSet = 0;
  tipTempSetStore = 0;
  tempReached = 0;
  ironIsInStand = 0;
  ironToolChange = 0;
  sensorLastOk = millis();
}

// Detects a shorted thermocouple or a dead sensor (reads low forever -> would heat forever)
// Call once per measurement
uint8_t sensorCheckFailed(void) {
  int16_t limit = static_cast<int16_t>(tipTempSet) - 20;
  if (limit > SENSOR_CHECK_TEMP) limit = SENSOR_CHECK_TEMP;

  if ((tipTempSet == 0) || (static_cast<int16_t>(tipTempIs) >= limit)) {
    sensorLastOk = millis();
    return 0;
  }
  return (millis() - sensorLastOk) > SENSOR_CHECK_TIME;
}

int16_t calculateHeatTime(void) {
  int16_t newHeatTime; // signed!
  int16_t difference = static_cast<int16_t>(tipTempSet - tipTempIs);
  if (tempReached) {
    esum += difference;
    if (esum > ESUM_MAX) esum = ESUM_MAX;
    if (tipTempIs > tipTempSet + 5) esum -= 50;
    if (tipTempIs > tipTempSet + 10) esum -= 25;
    // No negative sum: it would build up while cooling down and block heating afterwards
    if (esum < 0) esum = 0;
  } else {
    esum = 0;
    if (tipTempIs > tipTempSet - 15) tempReached = 1;
  }
  // Schedule next measurement if required
  if (difference <= 0) {
    return 0;
  }

  newHeatTime = sqrt(difference);
  if (tempReached) {
    // extra heat via integration
    newHeatTime += (esum >> KI);
  } else {
    // tbd 1 or 2 or 3
    newHeatTime += 1;
  }
  if (newHeatTime < 0) {
    newHeatTime = 0;
  }
  //Overshoot Protection
  if (newHeatTime > T_MAX_HEAT) {
    newHeatTime = T_MAX_HEAT;
  }

  return newHeatTime;
}


void displayErrorCode(void) {
  /* Error Codes:

     1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16
     O v r H e a t !
                       N  e  g
                                   S  C  V
                                   S  C  G
                                      O  C
  */
  if (g_errorCode) {
    if ( g_errorCode & ERROR_CODE_OVERHEAT) {
      lcd.setCursor(0, 1);
      lcd.print("OvrHeat!");
    }
    if ((g_errorCode & ERROR_CODE_NOTOOL) && (ironToolChange == 0)) {
      lcd.setCursor(0, 1);
      lcd.print("No Tool");
    }
    if ( g_errorCode & ERROR_CODE_SENSOR) {
      lcd.setCursor(0, 1);
      lcd.print("Sensor Error    ");
    }
    if ( g_errorCode & ERROR_CODE_ZEROCROSS) {
      lcd.setCursor(0, 1);
      lcd.print("No Mains Signal ");
    }
  }

}

uint16_t readTempSensAveraged(void) {
  uint32_t avg = 0;
  uint16_t samples = (1 << AVERAGEING_SAMPLES);
  for (uint16_t i = 0; i < samples; i++) {
    avg += readTempSens();
  }

  // Average and cast to int (cut off decimal places)
  avg = (avg >> (AVERAGEING_SAMPLES));
  return static_cast<uint16_t>(avg);
}

uint16_t readTempSens(void) {
  uint16_t data = 0;
  digitalWrite(CS_PIN, LOW);
  cli();
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));  // Defaults
  data = (SPI.transfer(0x00) << 8);
  data |= SPI.transfer(0x00);
  SPI.endTransaction();
  digitalWrite(CS_PIN, HIGH);
  data = data >> 3;
  data = (uint16_t) data * 0.36;
  if (data > 1000 ) {
    g_errorCode |= ERROR_CODE_NOTOOL;
  } else{
    g_errorCode &= ~ERROR_CODE_NOTOOL;
  }
  sei();
  // Cut of no tool indicator, device id and state

  // Code dosent work for neg temp duen to no checking the MSBit(sign bit)
  //LSBit == 0.25 Celsius
  return (uint16_t) data ; // measured offset
}



void updateTipTempSet_EE (uint16_t val)
{
  eeprom_update_word(&eeTipTempSet, val);
}


uint16_t readTipTempSet_EE()
{
  return static_cast<uint16_t>(eeprom_read_word(&eeTipTempSet));
}
