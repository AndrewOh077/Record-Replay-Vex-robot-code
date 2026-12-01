#pragma region VEXcode Generated Robot Configuration
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "vex.h"
#include "iq_cpp.h"
using namespace vex;


// Brain should be defined by default
brain Brain;


// START IQ MACROS
#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))


#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)
// END IQ MACROS


// Robot configuration code.
inertial BrainInertial = inertial();
controller Controller = controller();


// generating and setting random seed
void initializeRandomSeed(){
  wait(100,msec);
  double xAxis = BrainInertial.acceleration(xaxis) * 1000;
  double yAxis = BrainInertial.acceleration(yaxis) * 1000;
  double zAxis = BrainInertial.acceleration(zaxis) * 1000;
  // Combine these values into a single integer
  int seed = int(
    xAxis + yAxis + zAxis
  );
  // Set the seed
  srand(seed);
}


void vexcodeInit() {
  // Initializing random seed.
  initializeRandomSeed();
}



// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;


#pragma endregion VEXcode Generated Robot Configuration


// delcaring motors and sensros
motor baseMotor = motor(PORT1, false);
motor v1Motor = motor(PORT2, false);
motor v2Motor = motor (PORT3, false);
motor gripperMotor = motor (PORT4, false);
timer SensorDisplayTimer;
timer ShutdownStallTimer;      
bool gripperPickup[1000] = {};      // gripper object pickup array
optical Optical3 = optical(PORT5);
distance Distance = distance(PORT6);
touchled TouchLED9 = touchled(PORT9);
bool running = true;
timer timeStop;


// degree limits for all the motors so we dont screw up the wires, change later when motors are in the arms
const double BaseLimit = 720.0;
const double v1Limit = 225.0;
const double v2Limit = 225.0;
const double gripLimit = 315.0;


double BaseMotorPos[1000] = {};    
double v1MotorPos[1000] = {};      
double v2MotorPos[1000] = {};      
double gripperMotorPos[1000] = {};
int SampleCount = 0;              
timer SampleTimer;                
const int SAMPLE_MS = 50;          
const int MAX_SAMPLES = 1000;    
const double TOLERANCE = 3;        
const double HOME_POS = 0;        
const double SNAP = 1.5;            
const double MIN_SPEED = 8;        
const double MAX_SPEED = 70;        
const double DEADBAND = 2;        


const double PICKUP_DISTANCE_MM = 80.0;
const int PICKUP_TIMEOUT_MS = 1000;
int pickupSamples = 0;

int baseSpeed = 0;
int v1Speed   = 0;
int v2Speed   = 0;
int gripSpeed = 0;


const int ACCEL_STEP = 10;  




void InitProgram()
{
  BrainInertial.calibrate();
  while (BrainInertial.isCalibrating()) {}

  gripperMotor.spin(reverse, 50, percent);
  wait(500, msec);
  gripperMotor.stop();
  gripperMotor.setPosition(0, degrees);


  v1Motor.spin(reverse,25,percent);
  wait(500, msec);
  v1Motor.setPosition(0, degrees);
  v1Motor.spin(forward,25,percent);
  wait(750, msec);
  v1Motor.stop();

  
  v2Motor.spin(forward,25,percent);
  wait(600, msec);
  v2Motor.spin(reverse,25,percent);
  wait(500, msec);
  v2Motor.setPosition(0, degrees);
  wait(1250, msec);
  v2Motor.stop();

  
  baseMotor.setPosition(0, degrees);

  Brain.Screen.setCursor(1, 1);
  BrainInertial.resetRotation();

}


int JoystickToSpeed(int axisValue, int maxSpeed)
{


  if(abs(axisValue) < 5)
  {
    return 0;
  }


  return axisValue * maxSpeed / 100;
}


int V1JoystickToSpeed(int axisValue, int maxSpeed)
{


  if(abs(axisValue) < 5)
  {
    return 0;
  }


  if (axisValue < 0)
  {
    return (axisValue * (maxSpeed-20) / 100);
  }


  return axisValue * maxSpeed / 100;
}


void driveJoint(motor &joint, int speed, int jointLimit)
{


  double pos = joint.position(degrees);


  if (speed > 0 && pos < jointLimit)
  {
    joint.spin(forward, speed, percent);
  }
  else if (speed < 0 && pos > 0)
  {
    joint.spin(reverse, -speed, percent);
  }
  else
  {
    joint.stop();  
  }
}


bool IsObjectPickup()
{
  return Distance.isObjectDetected() && Distance.objectDistance(mm) <= PICKUP_DISTANCE_MM;
}


// starts/resets old recording
void StartRecording()
{
  SampleCount = 0;      
  pickupSamples = 0;
  SampleTimer.clear();  
}


void Record()
{  
  if (SampleCount < MAX_SAMPLES && SampleTimer.time(msec) >= SampleCount * SAMPLE_MS)
  {
    // record !!! YAYYAYAY
    BaseMotorPos[SampleCount] = baseMotor.position(degrees);
    v1MotorPos[SampleCount] = v1Motor.position(degrees);
    v2MotorPos[SampleCount] = v2Motor.position(degrees);
    gripperMotorPos[SampleCount] = gripperMotor.position(degrees);
    gripperPickup[SampleCount] = IsObjectPickup();
    if (gripperPickup[SampleCount]){
      pickupSamples++;
    }

    SampleCount++;
  }
}


void FollowPos (motor &joint, double Target)
{
  double error = Target - joint.position(degrees);
  if (fabs(error) <= DEADBAND){
    joint.stop();           // IF SO: GTFO!
    return;
  }


  double speed = fabs(error) * SNAP;      
  if (speed < MIN_SPEED){
    speed = MIN_SPEED;        
  }
  if (speed > MAX_SPEED){
    speed = MAX_SPEED;        
  }


  if (error > 0)
  {
    joint.spin(forward, speed, percent);
  }
  else  
  {
    joint.spin(reverse, speed, percent);
  }
}


// EXTRA FUNCTIONS TO HELP OUT MAIN REPLAY FUNCTION
bool Arrived(motor &joint, double DesiredPos)
{
  return fabs(joint.position(degrees) - DesiredPos) <= TOLERANCE;  
}


bool StopRequested()
{
  return Controller.ButtonLUp.pressing() || Controller.ButtonRUp.pressing();
}


void Replay()
{
  if (SampleCount == 0){
    return; // GET OUT!
  }


  while (Controller.ButtonLUp.pressing())
  {
    wait(10, msec);
  }  


  if (pickupSamples == 0)
  {
    baseMotor.stop(); v1Motor.stop(); v2Motor.stop(); gripperMotor.stop();
    running = false;
    Brain.Screen.clearScreen();
    wait(2, seconds);
    return;
  }


  timer ReplayTimer;
  bool pickupFailed = false;
  timer MissTimer;
  bool missing = false;  
  while (!StopRequested() && !pickupFailed)    
  {
   
    ReplayTimer.clear();        
    while (!StopRequested() && ReplayTimer.time(msec) < 3000 && !(Arrived(baseMotor, BaseMotorPos[0]) && Arrived(v1Motor, v1MotorPos[0]) && Arrived(gripperMotor, gripperMotorPos[0])))
    {
      FollowPos(baseMotor, BaseMotorPos[0]);
      FollowPos(v1Motor, v1MotorPos[0]);
      FollowPos(v2Motor, v2MotorPos[0]);
      FollowPos(gripperMotor, gripperMotorPos[0]);
      wait(10, msec);
    }


    missing = false;
    double totalTime = (SampleCount - 1) * SAMPLE_MS;
    ReplayTimer.clear();
    while (!StopRequested() && !pickupFailed && ReplayTimer.time(msec) <= totalTime)
    {
      // WE GOTTA DO A LIL CALC TO BLEND POSITIONS FROM POINT A TO POINT B
      // e.g. DIVDE TIME AND MOVEMENT TO CALC MOVEMENT EVERY 0.01S TO REACH
      // POINT B IN 0.05s
     
      double exact = ReplayTimer.time(msec) / (double)SAMPLE_MS;   // e.g. 3.4 = 40% between sample 3 and 4
      int i = (int)exact;
      if (i >= SampleCount){
        i = SampleCount - 1; //time on replay timer / 50ms : Z   (i=3)
      }
      double fraction = exact - i; //decimal part of i
      int j = i + 1; // this would be the next entry after I (j=4)
      if (j >= SampleCount)
      {
        j = i;   // dont go past the end of the list
      }


      FollowPos(baseMotor, BaseMotorPos[i] + (BaseMotorPos[j] - BaseMotorPos[i]) * fraction);
      FollowPos(v1Motor, v1MotorPos[i] + (v1MotorPos[j] - v1MotorPos[i]) * fraction);
      FollowPos(v2Motor, v2MotorPos[i] + (v2MotorPos[j] - v2MotorPos[i]) * fraction);
      FollowPos(gripperMotor, gripperMotorPos[i] + (gripperMotorPos[j] - gripperMotorPos[i]) * fraction);


      if (gripperPickup[i] && !IsObjectPickup())
      {
        if(!missing)
        {
          MissTimer.clear();  
          missing = true;
        }
        else if(MissTimer.time(msec) >= PICKUP_TIMEOUT_MS)
        {  
          pickupFailed = true;
          running = false;
          Brain.Screen.clearScreen();
          Brain.Screen.printAt(10, 40, "Pickup Failed!");
        }
      }
      else
      {
        missing = false;
      }


      wait(10, msec);
    }


    wait(10, msec);
  }




  baseMotor.stop();
  v1Motor.stop();
  v2Motor.stop();
  gripperMotor.stop();
  while (running && Controller.ButtonLUp.pressing()){
    wait(10, msec);
  }
}


bool EaseToPos(motor &joint, double target, double maxSpeed)
{
  double error = target - joint.position(degrees);




  if (fabs(error) <= TOLERANCE)
  {
    joint.stop();            
    return true;
    Brain.Screen.print("CORRECT");
  }




  double speed = fabs(error) * 0.4;  
  if (speed < 5){
    speed = 5;
  }
  if (speed > maxSpeed){
    speed = maxSpeed;
  }




  if (error > 0){
    joint.spin(forward, speed, percent);
  }
  else{
    joint.spin(reverse, speed, percent);
  }          




  return false;
}


bool ShutDown()
{
  if (!EaseToPos(gripperMotor, HOME_POS, 30)){
    return false;
  }
  if (!EaseToPos(baseMotor,    HOME_POS, 30)){
    return false;
  }
  if (!EaseToPos(v2Motor,      HOME_POS, 25)){
    return false;
  }
  return EaseToPos(v1Motor,    HOME_POS, 15);  
}


int Ramp(int current, int target)
{
  if (target > current + ACCEL_STEP){
    return current + ACCEL_STEP;    
  }
  if (target < current - ACCEL_STEP){
    return current - ACCEL_STEP;    
  }


  return target;                      
}


void UpdateControls()
{    
  baseSpeed = Ramp(baseSpeed, JoystickToSpeed(-Controller.AxisC.position(), 100));
  v1Speed   = Ramp(v1Speed,   V1JoystickToSpeed(Controller.AxisD.position(), 40));
  v2Speed   = Ramp(v2Speed,   JoystickToSpeed(-Controller.AxisA.position(), 70));
  gripSpeed = Ramp(gripSpeed, JoystickToSpeed(-Controller.AxisB.position(), 70));




  driveJoint(baseMotor, baseSpeed, BaseLimit);
  driveJoint(v1Motor, v1Speed , v1Limit);
  driveJoint(v2Motor, v2Speed , v2Limit);
  driveJoint(gripperMotor, gripSpeed , gripLimit);




  if (Controller.ButtonRUp.pressing())
  {
    running = false;
  }
}




int main()
{
  vexcodeInit();
  Brain.Screen.printAt(10, 20,  "Final Project");
  Brain.Screen.printAt(10, 40,  "Manual: RDown");
  Brain.Screen.printAt(10, 60,  "Record:  LDown");
  Brain.Screen.printAt(10, 80,  "Replay:  LUp");
  Brain.Screen.printAt(10, 100, "Shutdown: RUp");




  baseMotor.setStopping(hold);
  v1Motor.setStopping(hold);
  v2Motor.setStopping(hold);
  gripperMotor.setStopping(brake);
  InitProgram();




  bool wasRecording = false;  
  TouchLED9.on(blue);


  while(running)
  {
    UpdateControls(); // checks every input to see any changes
    wait(10,msec);




    if (Controller.ButtonLDown.pressing())
    {
      if (!wasRecording)
      {
        StartRecording();
        Brain.Screen.clearScreen();
        Brain.Screen.printAt ( 10 , 40, "Recording..." );
        TouchLED9.setBlink(red, 0.5, 0.5);  
      }
      wasRecording = true;


      Record();              
    }
    else
    {
    if (wasRecording)                      
    {
        TouchLED9.on(blue);
        Brain.Screen.clearScreen();
        Brain.Screen.printAt(10, 40, "Manual Mode");
    }
   
    wasRecording = false;


    }




    if (Controller.ButtonLUp.pressing())
    {
      Brain.Screen.clearScreen();
      Brain.Screen.printAt ( 10 , 40, "Replaying..." );
      TouchLED9.on(green);
      Replay();


      if (running)
      {
        TouchLED9.on(blue);
        Brain.Screen.clearScreen();
        Brain.Screen.printAt ( 10 , 40, "Manual Mode" );
      }
    }




    if (TouchLED9.pressing())
    {
      running = false;
    }
  }




  const int SHUTDOWN_TIMEOUT_MS = 20000;
  timeStop.clear();  
  ShutdownStallTimer.clear();
  TouchLED9.on(purple);
  Brain.Screen.clearScreen();
  Brain.Screen.printAt ( 4 , 20, "Shutting down..." );
  bool shutdownDone = false;




  while (!shutdownDone && timeStop.time(msec) < SHUTDOWN_TIMEOUT_MS)
  {
    shutdownDone = ShutDown();
    wait(10, msec);
  }


  Brain.Screen.clearScreen();
  Brain.Screen.printAt ( 4 , 20, "Shutdown Complete" );


  TouchLED9.off();
  baseMotor.stop();
  v1Motor.stop();
  v2Motor.stop();
  gripperMotor.stop();
  wait(1, sec);
  Brain.programStop();


  return EXIT_SUCCESS;
}



