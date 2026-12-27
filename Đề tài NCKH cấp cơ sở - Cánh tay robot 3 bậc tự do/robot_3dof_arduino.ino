#include <Arduino.h>
#include "EEPROM.h"
#include <Servo.h>
#include <AccelStepper.h>
#include <MultiStepper.h>
#include <Wire.h> 
#include <LiquidCrystal_I2C.h>

//nut nhan menu
#define LEARN   32
#define RUN_PROGRAM 47
#define DELETE_PROGRAM 45

#define STEP_X 54
#define STEP_Y 60
#define STEP_Z 46

#define DIR_X 55
#define DIR_Y 61
#define DIR_Z 48

#define ENA_X 38
#define ENA_Y 56
#define ENA_Z 62

#define LIMIT_X  3
#define LIMIT_Y  14
#define LIMIT_Z  18

// Microstep 1/16. Reducer 4.5 : 1. 
#define MAX_STEP_X 7400
#define MAX_STEP_Y 4800
#define MAX_STEP_Z 4000

// --- EEPROM Settings ---
const uint16_t EEPROM_COUNT_ADDR = 0;       // Address 0 stores how many points are saved
const uint16_t EEPROM_START_DATA_ADDR = 2;  // Address 2 is where the actual struct points begin
uint16_t nTotalSavedPoints = 0;              // Counter for saved points

// Create objects for 3 stepper motor and 1 servo. 
AccelStepper stepX(1,STEP_X, DIR_X, ENA_X);
AccelStepper stepY(1,STEP_Y, DIR_Y, ENA_Y);
AccelStepper stepZ(1, STEP_Z, DIR_Z, ENA_Z);
Servo sg90;

// Create LCD object
LiquidCrystal_I2C lcd(0x3f ,20,4); //20: SDA; 21: SCL

struct __attribute__((__packed__)) POS {
  uint16_t nStepX;
  uint16_t nStepY;
  uint16_t nStepZ;
  uint8_t  nGripper;
};

POS sLastRobot, sCurrentRobot;  // Store positions of robot
POS sReadRobot;   // Store robot's positions that read from flash
POS sSerialData;  // Store robot's positions that receive from PC via serial communication. 

volatile bool bNewDataAvailable = false;
volatile bool bLearn , bRunProgram, bDeleteProgram;
volatile bool bLastLearn=1, bLastRunProgram=1, bLastDeleteProgram=1;

// Function declarations
void home_YZ();
void home_X();
void home();
void main_screen();
void parameters();
void learn_current_positions();
void run_stored_program();
void delete_program();
void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);

    // Configure LCD 1604
  lcd.init();
  lcd.backlight();

  // Configure servo sg90
  sg90.attach(4);

  // Configure input buttons
  pinMode(LEARN, INPUT_PULLUP);
  pinMode(RUN_PROGRAM, INPUT_PULLUP);
  pinMode(DELETE_PROGRAM, INPUT_PULLUP);

  // Configure limit switches.
  pinMode(LIMIT_X, INPUT_PULLUP);
  pinMode(LIMIT_Y, INPUT_PULLUP);
  pinMode(LIMIT_X, INPUT_PULLUP);

  // Configure stepper motors
  //   Sets the inversion for stepper driver pins
  // \param[in] directionInvert True for inverted direction pin, false for non-inverted
  // \param[in] stepInvert True for inverted step pin, false for non-inverted
  // \param[in] enableInvert True for inverted enable pin, false (default) for non-inverted

  stepX.setEnablePin(ENA_X);
  stepX.setPinsInverted(false, false, true);  
  stepY.setEnablePin(ENA_Y);
  stepY.setPinsInverted(false, false, true);
  stepZ.setEnablePin(ENA_Z);
  stepZ.setPinsInverted(false, false, true);

  // Waiting screen 
  lcd.setCursor(3, 0);
  lcd.print("Robot start");
  lcd.setCursor(3, 1);
  lcd.print("Homing...");

  // Homing Sequence
  home();
  sCurrentRobot = {MAX_STEP_X/2,0,0,0};

  stepX.enableOutputs();
  stepY.enableOutputs();
  stepZ.enableOutputs();
  stepX.setMaxSpeed(5000);
  stepX.setAcceleration(3000); 
  stepY.setMaxSpeed(5000);
  stepY.setAcceleration(3000); 
  stepZ.setMaxSpeed(5000);
  stepZ.setAcceleration(3000);  

  // Ready display
  lcd.clear();
  lcd.setCursor(3, 1);
  lcd.print("Robot ready");
  delay(2000);

  // Display main screen
  main_screen();

}

void loop() {
  // put your main code here, to run repeatedly:
  // Check button's state
  bLearn = digitalRead(LEARN);
  bRunProgram = digitalRead(RUN_PROGRAM);
  bDeleteProgram = digitalRead(DELETE_PROGRAM);

  // USER HITS LEARN BUTTON =================
  if(bLearn != bLastLearn)
  {
    if(bLearn ==0)
    {
      // Save current positions to flash
      learn_current_positions();
    }
    bLastLearn = bLearn;
  }

  // USER HITS RUN_PROGRAM BUTTON =============
  if(bRunProgram != bLastRunProgram)
  {
    if(bRunProgram ==0)
    {
      // Read saved points on flash the run sequentially
      run_stored_program();
    }
    bLastRunProgram = bRunProgram;
  }

  // USER HITS DELETE_PROGRAM ================
  if(bDeleteProgram != bLastDeleteProgram)
  {
    if(bDeleteProgram ==0)
    {
      // Delete all points stored in flash, ready for new program
      delete_program();
    }
    bLastDeleteProgram = bDeleteProgram;
  }

  // Handle new incoming serial data
  if (bNewDataAvailable) 
  {
      // Copy sSerailData data to sRobot
      sCurrentRobot = sSerialData;
      // Reset the flag
      bNewDataAvailable = false; 
  }

  // If something has changed, update Robot's positions. 
  sg90.write(sCurrentRobot.nGripper);
  if(sCurrentRobot.nStepX != sLastRobot.nStepX || sCurrentRobot.nStepY!= sLastRobot.nStepY || sCurrentRobot.nStepZ!= sLastRobot.nStepZ)
  {
    
    // Clamp first to make sure the robot won't go out of working space
    if(sCurrentRobot.nStepX >7400) sCurrentRobot.nStepX = 7400;
    if(sCurrentRobot.nStepY >4800) sCurrentRobot.nStepY = 4800;
    if(sCurrentRobot.nStepZ >4000) sCurrentRobot.nStepZ = 4000;

    stepX.moveTo(sCurrentRobot.nStepX);
    stepY.moveTo(sCurrentRobot.nStepY);
    stepZ.moveTo(sCurrentRobot.nStepZ);

    while(stepX.distanceToGo()!=0 || stepY.distanceToGo()!=0|| stepZ.distanceToGo()!=0)
    {
      stepX.run();
      stepY.run();
      stepZ.run();
    } 
    
    // Update last robot's positions for comparation
    sLastRobot = sCurrentRobot;
  }

  main_screen();
}

void parameters(POS sPos)
{
    // --- LINE 2 (Row Index 1): Print X and Y ---
    lcd.setCursor(0, 1);
    lcd.print("X:");
    lcd.print(sPos.nStepX);
    lcd.print("    "); // Clear trailing digits
    
    lcd.setCursor(8, 1); // Jump to the middle of the screen
    lcd.print("Y:");
    lcd.print(sPos.nStepY);
    lcd.print("    ");

    // --- LINE 3 (Row Index 2): Print Z and Servo ---
    lcd.setCursor(16, 0); // Will now align perfectly at column 0
    lcd.print("Z:");
    lcd.print(sPos.nStepZ);
    lcd.print("    ");
    
    lcd.setCursor(4, 2);
    lcd.print("Sr:");
    lcd.print(sPos.nGripper);        
    lcd.print("    ");
}


void main_screen()
{
    // Read how many points were previously saved from last time
    EEPROM.get(EEPROM_COUNT_ADDR, nTotalSavedPoints);
    
    // Safety check: If EEPROM was never used, it defaults to 65535. Reset it to 0.
    if (nTotalSavedPoints == 65535) {
      nTotalSavedPoints = 0;
      EEPROM.put(EEPROM_COUNT_ADDR, nTotalSavedPoints);
    }
    lcd.clear();
    lcd.print("ROBOT ARM");            
    lcd.setCursor(16, 1);
    lcd.print("POINTS: ");       
    lcd.setCursor(5, 3);
    lcd.print(nTotalSavedPoints);
    parameters(sCurrentRobot);  
    lcd.setCursor(4, 0);
    delay(100);
    
}

void home_YZ()
{
  int nHomeY = 0; int nHomeZ = 0;

  stepY.setMaxSpeed(1000);
  stepY.setAcceleration(1000);
  stepZ.setMaxSpeed(1000);
  stepZ.setAcceleration(1000);  
  stepY.enableOutputs();
  stepZ.enableOutputs();

  while(digitalRead(LIMIT_Y)==0 and digitalRead(LIMIT_Z)==0)  // NC SWITCHES
  {
    stepY.moveTo(nHomeY);
    stepZ.moveTo(nHomeZ);
    nHomeY --;  
    nHomeZ --;
    stepY.run();
    stepZ.run();
  }

  while(digitalRead(LIMIT_Y)==0)
  {
    stepY.moveTo(nHomeY);
    nHomeY --;
    stepY.run();
  }
  stepY.setCurrentPosition(0);

  while(digitalRead(LIMIT_Z)==0)
  {
    stepZ.moveTo(nHomeZ);
    nHomeZ --;
    stepZ.run();        
  }
  stepZ.setCurrentPosition(0);
}

void home_X()
{
  int nHomeX = 0;
  stepX.setMaxSpeed(1000);
  stepX.setAcceleration(1000);  
  stepX.enableOutputs();

  while(digitalRead(LIMIT_X)==0)
  {
    stepX.moveTo(nHomeX);
    nHomeX --;
    stepX.run();
  }
  stepX.setCurrentPosition(0);
}

void home()
{
  home_YZ();
  home_X();
}

void learn_current_positions()
{
  // Calculate address to save 
  uint16_t nTargetAddress = EEPROM_START_DATA_ADDR + (nTotalSavedPoints* sizeof(POS));
  // Check if we have run out of EEPROM space
  if(nTargetAddress+ sizeof(POS)>=4096)
  {
    lcd.clear();
    lcd.setCursor(4,0);
    lcd.print("ERROR:");
    lcd.setCursor(0,1);
    lcd.print("FULL MEMORY!");
    delay(1000);
    return;
  }

  // Save the current positions (point) into that target memory
  EEPROM.put(nTargetAddress, sCurrentRobot);
  // Increase count and save the update count to EEPROM address 0x00
  nTotalSavedPoints ++;
  EEPROM.put(EEPROM_COUNT_ADDR, nTotalSavedPoints);

  lcd.clear();
  lcd.setCursor(4,0);
  lcd.print("Learned!");
  delay(1000);
}

void run_stored_program()
{
  
  if(nTotalSavedPoints==0)
  {
    lcd.clear();
    lcd.setCursor(3,0);
    lcd.print("NO PROGRAM!");
    delay(2000);
    return;
  }

  while(1)
  {
    
    // Loop through every recorded point in order.
    for(uint16_t i =0; i<nTotalSavedPoints; i++)
    {
      POS sStoredPoint;
      uint16_t nTargetAddress = EEPROM_START_DATA_ADDR + (i*sizeof(POS));
      // Pull out the stored point
      EEPROM.get(nTargetAddress, sStoredPoint);

      // Update screen
      lcd.clear();
      lcd.setCursor(2, 0);
      lcd.print("Running:");
      lcd.setCursor(10, i);
      parameters(sStoredPoint);

      // Run to the target point
      stepX.moveTo(sStoredPoint.nStepX);
      stepY.moveTo(sStoredPoint.nStepY);
      stepZ.moveTo(sStoredPoint.nStepZ);
      while(stepX.distanceToGo()!=0 || stepY.distanceToGo()!=0|| stepZ.distanceToGo()!=0)
      {
        stepX.run();
        stepY.run();
        stepZ.run();
      } 
      sg90.write(sStoredPoint.nGripper);
      delay(500);
    }
  }
}

void delete_program()
{
  nTotalSavedPoints = 0;
  
  // Simply overprint the counter at address 0 to zero.
  // Next time we LEARN, it will overprint the old data blocks safely.
  EEPROM.put(EEPROM_COUNT_ADDR, nTotalSavedPoints);

  lcd.clear();
  lcd.setCursor(3,0);
  lcd.print("DELETED");
  delay(2000);
}

// HANDLE SERIAL INTERRUPT
void serialEvent() {
  // Check if the complete packet (7 bytes) has landed in the background buffer
  if (Serial.available() >= sizeof(POS)) {
    
    // Read the binary block directly into our structure memory location
    Serial.readBytes((char*)&sSerialData, sizeof(POS));
    
    // Alert the main loop that fresh data is ready to display
    bNewDataAvailable = true;
  }
}
