#include <PestoLink-Receive.h>
#include <Alfredo_NoU3.h>
#include <AlfredoFusion.h>

//button bind variables
bool shooterButtonHeld = false;
bool shooterLowButtonHeld = false;
bool shooterMediumButtonHeld = false;
bool shooterHighButtonHeld = false;
bool intakeButtonHeld = false;
bool outtakeButtonHeld = false;
bool flushButtonHeld = false;
bool autoStartButtonHeld = false;
bool crawlButtonHeld = false;
bool autoStopButtonHeld = false;

// variable for auto
unsigned long autoStartTimeMilli = 0; //start time for auto

//variable for battery check 
unsigned long lastBatteryCheck = 0;

//variables for shooter
unsigned long shooterStartTime;
const unsigned long shooterDelayMs = 1200; //shooter spool up time in milliseconds

//enum for shooter speedds
enum shooterSpeedState {
    low,
    medium,
    high
};
//array for shooter power
const float shooterSpeeds[] = {
    0.80, //was .85
    0.925,
    1.0
};
//enum for shooter speed is used to select from the array. ie low = shooterSpeed[0]
//default shooter speed
shooterSpeedState shooterSpeed = medium;

//variables for intake agitation
enum intakeState{
  forward,
  backward
};
intakeState intakeDirection = forward;

unsigned long intakeStartTime;
const unsigned long intakeInterval = 500; // how long one cycle of intake agitation lasts
const unsigned long intakeDelay = 150; //how long the intake stops between switching directions

//drive variables
float throttle; 
float rotation;

//robot states
enum robotState {
  idle,
  intaking,
  outtaking,
  shooting,
  shootingAndIntaking,
  flush
};

robotState currentState = idle;
robotState previousState = idle;
//match mode
enum robotMode{
  autonomous,
  teleoperated
};

robotMode mode = teleoperated;

//creates motor objects
NoU_Motor shooterRight(3);
NoU_Motor shooterLeft(6);//6
NoU_Motor indexerMotor(5);//5
NoU_Motor intakeRight(1);
NoU_Motor intakeLeft(8);
NoU_Motor driveRight(2);
NoU_Motor driveLeft(7);


// This creates the drivetrain object, you shouldn't have to mess with this
NoU_Drivetrain drivetrain(&driveLeft, &driveRight);

void setup() {
    //EVERYONE SHOULD CHANGE "NoU3_Bluetooth" TO THE NAME OF THEIR ROBOT HERE BEFORE PAIRING THEIR ROBOT TO ANY LAPTOP
    PestoLink.begin("Sigma Team 138");
    Serial.begin(115200);
    NoU3.begin();

    // If a motor in your drivetrain is spinning the wrong way, change the value for it here from 'false' to 'true'
    driveLeft.setInverted(false);
    driveRight.setInverted(true);
    drivetrain.setMinimumOutput(0.45);
    drivetrain.setDeadband(0.1);
    drivetrain.setExponent(1.1);
    drivetrain.setMaximumOutput(1.0);
}

//sets shooter motors to a set speed
void shooterActivate(float speed){
  shooterRight.set(-speed);
  shooterLeft.set(speed);
}

//method that starts up the shooter and starts indexer after a set delay
void shootFuel(float speed){
  shooterActivate(speed);
  if (millis()-shooterStartTime>=shooterDelayMs){
    indexFuel(1);
  } else{
    indexFuel(0);
  }
  
}

//runs indexer at a set speed
void indexFuel(float speed){
  indexerMotor.set(speed);
}

//runs intake at set speed
void runIntake(float speed){
    intakeLeft.set(speed);
    intakeRight.set(-speed);
}

//does lynk style intake agitation where it goes forward and backwards with a delay
//loops forward --> delay --> backward --> delay
void agitateFuel(){
  unsigned long time = millis()-intakeStartTime;
  if (time <= intakeInterval-intakeDelay){
    runIntake((intakeDirection == forward) ? 1 : -0.4);//tenerary operator to determine intake speed. Forward is 0.3 Backward is -0.3
  } else if(time <= intakeInterval){
    runIntake(0);
  } else {
    intakeDirection = (intakeDirection == forward) ? backward : forward; //uses tenerary operator: variable = (condition) ? value_if_true : value_if_false;
    intakeStartTime = millis();
  }
}

void robotIdle(){ //all mechanisms regarding fuel do nothing
  indexFuel(0);
  runIntake(0);
  shooterActivate(0);
}

void reverseEverything(){  //reverses all mechanisms regarding fuel
  shooterActivate(-1);
  indexFuel(-1);
  runIntake(-1);
}

//returns time elapsed in auto in seconds
float autoTimer(){
  return((millis()-autoStartTimeMilli)/1000.0);
}

//routine for auto, actions are based on how time is elapsed in auto
void autoRoutine (float time){
  if (time >= 0 && time <= 1.3){
    currentState = idle;
    throttle = 0.2;
    rotation = 0;
  } else if(time>1.3 && time<=15){
    shooterSpeed=medium;
    currentState = shooting;
    throttle = 0;
    rotation = 0;
  } else if(time>15 && time <=20){
    currentState = shootingAndIntaking;
    throttle = 0;
    rotation = 0;
  }
  else{
    aStop();
  } 
}

void aStop(){
  mode = teleoperated;
  currentState = idle;
  throttle = 0;
  rotation = 0;
}

void state(){
  if (currentState != previousState){ // detects if a state has changed
    if (currentState == shooting) {
        intakeStartTime = millis(); //sets start time for intake agitation
    }
    if ((currentState == shooting || currentState == shootingAndIntaking) && (previousState != shooting && previousState != shootingAndIntaking)){
        shooterStartTime = millis(); // start time for shooter does not reset if shooter was on in the past mode
    }
    previousState = currentState;
  }
  switch (currentState){ //defines behavior based on state of robot
    case idle:
    robotIdle();
    break;
    case intaking:
    runIntake(1);
    indexFuel(0);
    shooterActivate(0);
    break;
    case outtaking:
    runIntake(-1);
    indexFuel(0);
    shooterActivate(0);
    break;
    case shooting:
    shootFuel(shooterSpeeds[shooterSpeed]);
    agitateFuel();

    break;
    case flush:
    indexerMotor.set(-1);
    //reverseEverything();
    break;
    case shootingAndIntaking:
    shootFuel(shooterSpeeds[shooterSpeed]);
    runIntake(1);
    break;
    default:
    break;
    }
}

//reads all buttons, reduces the amount of button reads 
void readButtons(){
  shooterButtonHeld = PestoLink.buttonHeld(7); //right trigger
  shooterLowButtonHeld = PestoLink.buttonHeld(0); //y button
  shooterMediumButtonHeld = PestoLink.buttonHeld(2); //x button
  shooterHighButtonHeld = PestoLink.buttonHeld(3); //a button
  intakeButtonHeld = PestoLink.buttonHeld(6); //left trigger
  outtakeButtonHeld = PestoLink.buttonHeld(4); //left bumper
  flushButtonHeld = PestoLink.buttonHeld(1); //b button
  autoStartButtonHeld = PestoLink.buttonHeld(15); //dpad right
  autoStopButtonHeld = PestoLink.buttonHeld(14);
  crawlButtonHeld = PestoLink.buttonHeld(5); //right bumper

}


void loop() {
    // This measures your battery's voltage and sends it to PestoLink
    if (millis()-lastBatteryCheck >= 500){
      float batteryVoltage = NoU3.getBatteryVoltage();
      PestoLink.printBatteryVoltage(batteryVoltage);
      lastBatteryCheck = millis();
    }
    readButtons();
    switch (mode){
      case(autonomous):
      if (autoStopButtonHeld){
        aStop();
      } else{
        autoRoutine(autoTimer());
      }
      break;
      case(teleoperated):
      //starts auto
      if (autoStartButtonHeld){
        autoStartTimeMilli = millis();
        mode = autonomous;
      }
      //drive sticks
      throttle = PestoLink.getAxis(1);
      rotation = -PestoLink.getAxis(2);
      //all mechanisms on robot
      if(flushButtonHeld){
        currentState = flush;
      }else if (shooterButtonHeld && intakeButtonHeld){
        currentState = shootingAndIntaking;
      }else if (shooterButtonHeld){
        currentState = shooting;
      } else if (intakeButtonHeld){
        currentState = intaking;
      } else if (outtakeButtonHeld){
        currentState = outtaking;
      } else{
        currentState = idle;
      }
      //changes shooter state 
      if (shooterHighButtonHeld){
        shooterSpeed = high;
      } else if (shooterMediumButtonHeld){
        shooterSpeed = medium;
      } else if (shooterLowButtonHeld){
        shooterSpeed = low;
      }
      //if held, all stick inputs are lowered this is for precise aiming
      if (crawlButtonHeld){
        throttle = 0.4*throttle;
        rotation = 0.4*rotation;
      }
      break;
    }
    state();
    if (PestoLink.isConnected()){
      drivetrain.arcadeDrive(throttle, rotation);
    } else {
      NoU3.stopMotors();
      mode = teleoperated;
      currentState = idle;
    }
}