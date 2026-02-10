#include <Adafruit_Sensor.h>
#include <DHT.h>
#include <DHT_U.h>
#include <Servo.h>
#include <LiquidCrystal.h>
#include <List.hpp>
#include <MQ135.h>

float minuteUpdateTimer = -28;
int64_t initializeTime;
int64_t currentTime;

const int DHTPin = A3;
DHT dht(DHTPin, DHT11);
float temperature;
float humidity; //Temperature and humidity sensor

const int mqPin = A4;
MQ135 mqSensor(mqPin);
float harmingGasReading;
float fireSafetyGasReadingDelta = 200; //in case of fire the ppm difference will be big, so this is the method of knowing if it is fire
bool isThereFire;

Servo servoRoom;
Servo servoOut;
bool isVentilationValveOpen; //Valve servos

bool isOverrodeByHand;
int64_t timeOfOverride;

const int buttonInputPin = A0;
bool isButtonInputPressed;
bool isInputTriggered;
int64_t inputStartHoldTime;
bool wasInputHeld;
bool canInputTrigger;
int64_t lastInputPushTime = 0; // Input button
int consecutiveInputButtonPushes;
bool hadSetStartVentilationTime;

bool isInAddMode;
int32_t timeAdd;
int addingLineIndex;
int timeSetByButton;
int previousSetNumber; //Adding time to scedule

const int buttonEnterPin = A1;
bool isButtonEnterPressed;
bool isEnterTriggered;
int64_t enterStartHoldTime;
bool wasEnterHeld;
bool canEnterTrigger;

const int buttonReturnPin = A2;
bool isButtonReturnPressed;
bool isReturnTriggered;
int64_t returnStartHoldTime;
bool wasReturnHeld;
bool canReturnTrigger;
int currentRemoveOptionIndex;
bool isInRemoveMode;

LiquidCrystal lcd(2,3,4,5,6,7);
bool lcdNeedUpdate = true;
int64_t blinkStartTime;
bool isBlinking; //LCD, blinking and updating

const int ventilationFanPin = 13;

const int humidifierPin = 12;
bool isHumidifierOn;

float minTemp = 21;
float maxTemp = 25; //Temperature settings according to research

float humidityMin = 40;
float humidityMax = 80;

float maxPPM = 700;
float safePPM = 500;

//USER INPUT ↓
List<int32_t> timeStartVentilation;
List<int32_t> timeEndVentilation;

void setup() {
  Serial.begin(9600);

  lcd.begin(16, 2);

  dht.begin();

  servoRoom.attach(10);
  servoOut.attach(11);

  pinMode(ventilationFanPin, OUTPUT);
  pinMode(humidifierPin, OUTPUT);
  

  while (!Serial)
    ;

  String time = __TIME__;
  initializeTime = time.substring(0,2).toInt()*3600 + time.substring(3,5).toInt()*60 + time.substring(6,8).toInt();
}

void loop() {
  if (isThereFire)
    return;

  currentTime = initializeTime + millis() / 1000;
  if (isOverrodeByHand && millis()/1000 > timeOfOverride + 1200)
    isOverrodeByHand;

  MinuteUpdate();

  ButtonEnter();
  ButtonInput();
  ButtonRemove();

  RedactMode();
  Remove();
  Clear();
  
  Blink();
  UpdateLCD();

  if (isInAddMode && lcdNeedUpdate)
    UpdateLCDRedactMode();
}

void MinuteUpdate(){
  if (millis()/1000-minuteUpdateTimer < 30)
    return;

  minuteUpdateTimer = millis()/1000;

  Scedule();
  Term();
  Humidity();
  Gas();
} //Function is called every minute
void Scedule(){
  bool open;
  for (int i=0; i<timeStartVentilation.getSize(); i++){
    if (currentTime > timeStartVentilation[i] && currentTime < timeEndVentilation[i] || timeEndVentilation[i] < timeStartVentilation[i] && (currentTime > timeStartVentilation[i] ||currentTime < timeEndVentilation[i])){ //Account for 23:59-0:01 sceduled time
      open = true;
      break;
    }
  }

  if (isOverrodeByHand)
    return;

  if (open && !isVentilationValveOpen && temperature>minTemp+0.5){
    OpenValve();
  }
  if (!open && isVentilationValveOpen && temperature<maxTemp-0.5){
    CloseValve();
  }
} //Checks scedule if need to open/close valves
void Term(){
  temperature = dht.readTemperature();

  if (isOverrodeByHand)
    return;

  if (temperature > maxTemp && !isVentilationValveOpen){
    OpenValve();
  }
  if (temperature < minTemp && isVentilationValveOpen){
    CloseValve();
  }
} //Checks temperature readings to open/close valves
void Humidity(){
  humidity = dht.readHumidity();

  if ((humidity >= humidityMax || humidity <= humidityMin) && !isHumidifierOn){
    StartHumidifier();
  }
  if (humidity < humidityMax && humidity > humidityMin && isHumidifierOn){
    EndHumidifier();
  }
}
void Gas(){
  float previousReading = harmingGasReading;
  harmingGasReading = mqSensor.getCorrectedPPM(temperature, humidity);

  if (currentTime > initializeTime + 600 && previousReading > 100 && harmingGasReading - previousReading >= fireSafetyGasReadingDelta){
    CloseValve();
    EndHumidifier();
    isThereFire = true;
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("\xa8""o\xb6""ap!");
    lcd.print(previousReading);
    lcd.print(harmingGasReading);
    return;
  }

  if (isOverrodeByHand)
    return;

  if (temperature > minTemp && !isVentilationValveOpen && harmingGasReading > maxPPM){
    OpenValve();
  }
  if (temperature < maxTemp && isVentilationValveOpen && harmingGasReading < safePPM){
    CloseValve();
  }
}

void ButtonInput(){
  if (isInputTriggered)
    return;

  isButtonInputPressed = analogRead(buttonInputPin) > 300;
  if (isButtonInputPressed){
    delay(5);
    isButtonInputPressed = analogRead(buttonInputPin) > 300;
    if (isButtonInputPressed){
      if (!canInputTrigger){
        inputStartHoldTime = millis();
      }
      canInputTrigger = true;
      return;
    }
  }

  if (canInputTrigger){
    canInputTrigger = false;
    isInputTriggered = true;
    if (millis() - inputStartHoldTime > 2000){
      OpenValve();
      isInputTriggered = false;
      inputStartHoldTime = 1e19;
      isOverrodeByHand = true;
      timeOfOverride = millis()/1000;
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("\xa4""a\xbe""y\xe6""e\xbd""o \xbd""a:");
      lcd.setCursor(0,1);
      lcd.print("10 \xbc\xb8\xbdy\xbf");
      delay(4000);
      lcdNeedUpdate = true;
    }
  }
}
void ButtonRemove(){
  if (isReturnTriggered)
    return;

  isButtonReturnPressed = analogRead(buttonReturnPin) > 300;
  if (isButtonReturnPressed){
    delay(5);
    isButtonReturnPressed = analogRead(buttonReturnPin) > 300;
    if (isButtonReturnPressed){
      if (!canReturnTrigger){
        returnStartHoldTime = millis();
      }
      canReturnTrigger = true;
      return;
    }
  }

  if (canReturnTrigger){
    canReturnTrigger = false;
    isReturnTriggered = true;
    if (millis() - returnStartHoldTime > 2000){
      isReturnTriggered = false;
      returnStartHoldTime = 1e19;
      if (isInAddMode){
        if (hadSetStartVentilationTime){
          timeStartVentilation.remove(timeStartVentilation.getSize()-1);
        }
        isInAddMode = false;
        isInAddMode = false;
        lcdNeedUpdate = true;
        timeAdd = 0;

        previousSetNumber = timeSetByButton;
        timeSetByButton = 0;
        addingLineIndex  = 0;
        hadSetStartVentilationTime = false;
      }
      if (isInRemoveMode){
        isInRemoveMode = false;
        lcdNeedUpdate = true;
      }
    }
  }
}
void ButtonEnter(){
  if(isEnterTriggered)
    return;

  isButtonEnterPressed = analogRead(buttonEnterPin) > 300;
  if (isButtonEnterPressed){
    delay(5);
    isButtonEnterPressed = analogRead(buttonEnterPin) > 300;
    if (isButtonEnterPressed){
      if (!canEnterTrigger){
        enterStartHoldTime = millis();
      }
      canEnterTrigger = true;
      return;
    }
  }

  if (canEnterTrigger){
    canEnterTrigger = false;
    isEnterTriggered = true;
    if (millis() - enterStartHoldTime > 2000){
      CloseValve();
      isEnterTriggered = false;
      enterStartHoldTime = 1e19;
      isOverrodeByHand = true;
      timeOfOverride = millis()/1000;
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("oc\xbf""a\xbdo\xb3\xbbe\xbdo \xbd""a:");
      lcd.setCursor(0,1);
      lcd.print("10 \xbc\xb8\xbdy\xbf");
      delay(4000);
      lcdNeedUpdate = true;
    }
  }
}

void Clear(){
  if (isInAddMode || isInRemoveMode || !isInputTriggered)
    return;

  isInputTriggered = false;
  if (millis()/1000 - lastInputPushTime > 1){
    lastInputPushTime = millis()/1000;
    consecutiveInputButtonPushes = 0;
    return;
  }

  consecutiveInputButtonPushes += 1;
  lastInputPushTime = millis()/1000;
  
  if (consecutiveInputButtonPushes < 3)
    return;
  
  consecutiveInputButtonPushes = 0;
  timeStartVentilation.clear();
  timeEndVentilation.clear();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("\xA1pa\xe4\xb8\xba o\xc0\xb8\xe6""e\xbd");
  delay(4000);
  lcdNeedUpdate = true;
}
void RedactMode(){
  if (isInRemoveMode)
    return;

  if (isInAddMode){
    if (isEnterTriggered){
      isEnterTriggered = false;
      lcdNeedUpdate = true;
      switch (addingLineIndex){
        case 0:
          timeAdd += timeSetByButton*600;
          break;
        case 1:
          timeAdd += timeSetByButton*60;
          break;
        case 2:
          timeAdd += timeSetByButton*10;
          break;
        case 3:
          timeAdd += timeSetByButton;
          
          if (AddErrorCheck(!hadSetStartVentilationTime)){
            if(hadSetStartVentilationTime)
              timeStartVentilation.removeLast();

            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print("O\xc1\xb8\xb2\xba""a: \xbd""e\xb3""ep\xbd\xc3\xb9");
            lcd.setCursor(0, 1);
            lcd.print("\xbe""apa\xbc""e\xbf""p \xb3""pe""\xbc""e\xbd\xb8");
            delay(4000);
            isInAddMode = false;
            lcdNeedUpdate = true;
            timeAdd = 0;

            previousSetNumber = timeSetByButton;
            timeSetByButton = 0;
            addingLineIndex  = 0;
            hadSetStartVentilationTime = false;
            return;
          }

          if (!hadSetStartVentilationTime){
            timeStartVentilation.add(timeAdd*60);
          }
          else{
            timeEndVentilation.add(timeAdd*60);
            isInAddMode = false;
          }
          
          hadSetStartVentilationTime = !hadSetStartVentilationTime;
          timeAdd = 0;
          break;
        default:
          break;
      }

      previousSetNumber = timeSetByButton;
      timeSetByButton = 0;
      addingLineIndex += addingLineIndex == 3? -addingLineIndex : 1;
    }
    if (isInputTriggered){
      isInputTriggered = false;
      lcdNeedUpdate = true;
      switch (addingLineIndex){
        case 0:
          timeSetByButton = (timeSetByButton + 1)%3;
          break;
        case 1:
          timeSetByButton = previousSetNumber==2? (timeSetByButton + 1)%4 : (timeSetByButton + 1)%10;;
          break;
        case 2:
          timeSetByButton = (timeSetByButton + 1)%6;
          break;
        default:
          timeSetByButton = (timeSetByButton + 1)%10;
          break;
      }
      return;
    }
    if (isReturnTriggered){
      isReturnTriggered = false;
      lcdNeedUpdate = true;
      switch (addingLineIndex){
        case 0:
          timeSetByButton = timeSetByButton - 1 < 0? 2 : timeSetByButton-1;
          break;
        case 1:
          timeSetByButton = timeSetByButton - 1 < 0? (previousSetNumber==2? 4 : 9) : timeSetByButton-1;
          break;
        case 2:
          timeSetByButton = timeSetByButton - 1 < 0? 5 : timeSetByButton-1;
          break;
        default:
          timeSetByButton = timeSetByButton - 1 < 0? 9 : timeSetByButton-1;
          break;
      }
    }
    return;
  }

  if (!isEnterTriggered)
    return;

  isEnterTriggered = false;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("\xe0o\xb2""a\xb3\xc4\xbf""e \xb3pe\xbc\xc7");
  lcd.setCursor(0, 1);
  lcd.print("\xbepo\xb3""e\xbfp\xb8\xb3""a\xbd\xb8\xc7");
  delay(4000);
  lcdNeedUpdate = true;
  isInAddMode = true;
}
void Remove(){
  if (isInAddMode)
    return;

  if (isInRemoveMode){
    if (isEnterTriggered){
      isEnterTriggered = false;
      timeStartVentilation.remove(currentRemoveOptionIndex);
      timeEndVentilation.remove(currentRemoveOptionIndex);
      isInRemoveMode = false;

      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("\xa9\xe3""a\xbb""e\xbd""o");
      delay(4000);
      lcdNeedUpdate = true;
      return;
    }
    if (isInputTriggered){
      isInputTriggered = false;
      currentRemoveOptionIndex++;
      if (currentRemoveOptionIndex == timeStartVentilation.getSize())
        currentRemoveOptionIndex = 0;
    }
    if (isReturnTriggered){
      isReturnTriggered = false;
      currentRemoveOptionIndex--;
      if (currentRemoveOptionIndex == -1)
        currentRemoveOptionIndex = timeStartVentilation.getSize() - 1;
    }
    lcd.clear();
    lcd.setCursor(0,0);
    int timeStart = timeStartVentilation[currentRemoveOptionIndex]/60;
    int h1 = timeStart / 600;
    int h2 = timeStart / 60 % 10;
    int m1 = timeStart % 60 / 10;
    int m2 = timeStart % 10;
    lcd.print("H: ");
    lcd.print(h1);
    lcd.print(h2);
    lcd.print(":");
    lcd.print(m1);
    lcd.print(m2);

    lcd.setCursor(0,1);
    int timeEnd = timeEndVentilation[currentRemoveOptionIndex]/60;
    h1 = timeEnd / 600;
    h2 = timeEnd / 60 % 10;
    m1 = timeEnd % 60 / 10;
    m2 = timeEnd % 10;
    lcd.print("K: ");
    lcd.print(h1);
    lcd.print(h2);
    lcd.print(":");
    lcd.print(m1);
    lcd.print(m2);

    return;
  }

  if (!isReturnTriggered)
    return;

  isReturnTriggered = false;
  if (timeStartVentilation.getSize() == 0){
    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("\xa1pa\xe4\xb8\xba \xc0\xb8""c\xbf");
    delay(4000);
    lcdNeedUpdate = true;
    return;
  }
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("\xa9\xe3""a\xbb\xb8\xbf""e \xb3""pe""\xbc\xc7");
  lcd.setCursor(0,1);
  lcd.print("\xb8\xb7 \xb4pa\xe4\xb8\xba""a");
  delay(4000);
  lcdNeedUpdate = true;
  isInRemoveMode = true;

  lcd.clear();
  lcd.setCursor(0,0);
  int timeStart = timeStartVentilation[currentRemoveOptionIndex]/60;
  int h1 = timeStart / 600;
  int h2 = timeStart / 60 % 10;
  int m1 = timeStart % 60 / 10;
  int m2 = timeStart % 10;
  lcd.print("H: ");
  lcd.print(h1);
  lcd.print(h2);
  lcd.print(":");
  lcd.print(m1);
  lcd.print(m2);

  lcd.setCursor(0,1);
  int timeEnd = timeEndVentilation[currentRemoveOptionIndex]/60;
  h1 = timeEnd / 600;
  h2 = timeEnd / 60 % 10;
  m1 = timeEnd % 60 / 10;
  m2 = timeEnd % 10;
  lcd.print("K: ");
  lcd.print(h1);
  lcd.print(h2);
  lcd.print(":");
  lcd.print(m1);
  lcd.print(m2);
}

void Blink(){
  if (millis()-blinkStartTime<400)
    return;

  blinkStartTime = millis();

  isBlinking = !isBlinking;
  lcdNeedUpdate = true;
}
void OpenValve(){
  isVentilationValveOpen = true;
  digitalWrite(ventilationFanPin, HIGH);
  servoRoom.write(90);
  servoOut.write(95);
}
void CloseValve(){
  isVentilationValveOpen = false;
  digitalWrite(ventilationFanPin, LOW);
  servoRoom.write(30);
  servoOut.write(10);
}
void StartHumidifier(){
  isHumidifierOn = true;
  digitalWrite(humidifierPin, HIGH);
}
void EndHumidifier(){
  isHumidifierOn = false;
  digitalWrite(humidifierPin, LOW);
}

void UpdateLCD(){
  if (isInRemoveMode || isInAddMode || !lcdNeedUpdate)
    return;

  lcdNeedUpdate = false;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Te\xbc\xbe: ");
  int temp = (temperature*10);
  float tempNorm = temp/10.0;
  lcd.print(tempNorm);
  lcd.print(" C");
  lcd.setCursor(0,1);
  lcd.print("B\xbb""a\xb6: ");
  int hum = (humidity * 10);
  float humidityNorm = hum/10;
  lcd.print(humidityNorm);
  lcd.print(" %");
}
void UpdateLCDRedactMode(){
  lcdNeedUpdate = false;
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(!hadSetStartVentilationTime? "Ha\xc0""a\xbbo \xb3""e\xbd\xbf" : "Ko\xbd""e\xe5 \xb3""e\xbd\xbf");
  lcd.setCursor(0,1);
  switch (addingLineIndex){
    case 0:
      if (isBlinking)
        lcd.print("_");
      else
        lcd.print(timeSetByButton);
      lcd.print("0:00");
      break;
    case 1:
      lcd.print(timeAdd/600);
      if (isBlinking)
        lcd.print("_");
      else
        lcd.print(timeSetByButton);
      lcd.print(":00");
      break;
    case 2:
      lcd.print(timeAdd/600);
      lcd.print(timeAdd/60%10);
      lcd.print(":");
      if (isBlinking)
        lcd.print("_");
      else
        lcd.print(timeSetByButton);
      lcd.print("0");
      break;
    case 3:
      lcd.print(timeAdd/600);
      lcd.print(timeAdd/60%10);
      lcd.print(":");
      lcd.print(timeAdd%60/10);
      if (isBlinking)
        lcd.print("_");
      else
        lcd.print(timeSetByButton);
      break;
    default:
      break;
  }
}
bool AddErrorCheck(bool isStart){
  if (isStart){
    for (int i = 0; i < timeStartVentilation.getSize(); i++){
      int timeS = timeStartVentilation[i] / 60;
      int timeE = timeEndVentilation[i] / 60;
      if (timeAdd >= timeS && timeAdd <= timeE)
        return true;
    }
    return false;
  }

  for (int i  = 0; i < timeEndVentilation.getSize(); i++){
    int timeS = timeStartVentilation[i] / 60;
    int timeE = timeStartVentilation[i] / 60;
    if (timeAdd >= timeS && timeAdd <= timeE || timeStartVentilation[timeStartVentilation.getSize()-1] <= timeS && timeAdd >= timeE)
      return true;
  }
  return false;
}