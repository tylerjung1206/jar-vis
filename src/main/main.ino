/*
 * JAR-VIS - ME102B main state-machine skeleton
 *
 * Lecture structure:
 * Interrupt/timer flags
 *   -> Event checkers
 *   -> Response services
 *   -> switch (state)
 *
 * CONFIRMED HARDWARE
 *
 * Controller:
 *   Adafruit ESP32 Feather V2
 *
 * Shared I2C:
 *   SDA = GPIO22
 *   SCL = GPIO20
 *
 * Motor 1:
 *   BOTTOM
 *   Driver 1: DFRobot DRI0042
 *   Encoder 1
 *   INA260 address: 0x40
 *
 * Motor 2:
 *   TOP
 *   Driver 2: DFRobot DRI0042
 *   Encoder 2
 *   INA260 address: 0x41
 *
 * Both motors:
 *   Same 12 V, 35 RPM DC gearmotor with encoder
 *
 * Motor 1 performs BOTH bottom clamping and rotation.
 * Motor 1 continues running during SETTLING into SPINNING.
 *
 * Bottom force sensor:
 *   Tekscan A301-100
 *   Tekscan FLXLC-A mechanical load concentrator
 *
 * Motor power branches:
 *   12 V -> 5 A fuse -> INA VIN+ -> INA VIN- -> driver supply
 *
 * INA260 logic power:
 *   VCC = Feather 3.3 V
 *   Shared ground
 *
 * Feather power:
 *   12 V -> external 5 V converter -> Feather USB header pin
 *
 * Computer USB and external 5 V require power-source isolation
 * before being connected simultaneously.
 *
 * External LED:
 *   Soldered to the main 3.3 V rail.
 *   Remains a fixed power indicator.
 *
 * UNDECIDED / TODO
 *
 * Motor-driver GPIO assignments
 * Encoder GPIO assignments and supply wiring
 * Button and other sensor GPIO assignments
 * FSR read circuit and GPIO
 * Timer configuration
 * PID gains and operating setpoints
 * Operation timeouts
 * FSR/current grip and lost-grip decision rules
 *
 * This is a skeleton.
 * Motor commands and physical input processing remain TODO.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA260.h>


// %%%%%%%%%%%%%%%%% CONFIRMED HARDWARE %%%%%%%%%%%%%%%%%%%%%%%%

const int I2C_SDA_PIN = 22;
const int I2C_SCL_PIN = 20;

const uint8_t MOTOR1_INA_ADDRESS = 0x40;
const uint8_t MOTOR2_INA_ADDRESS = 0x41;

const uint8_t BOTTOM_MOTOR_ID = 1;
const uint8_t TOP_MOTOR_ID = 2;

Adafruit_INA260 inaMotor1;
Adafruit_INA260 inaMotor2;

bool motor1CurrentSensorInitialized = false;
bool motor2CurrentSensorInitialized = false;

// TODO: assign these signals for each motor:
//   PWM
//   IN1
//   IN2
//   Encoder A
//   Encoder B

// DRI0042:
//   PWM  = speed-control input
//   IN1  = direction/control input
//   IN2  = direction/control input
//   COM  = signal ground
//   PGND = power return
//   5VO  = 5 V OUTPUT

// Encoder drawing supports 3.3 V or 5 V supply.
// 3.3 V is recommended for the Feather interface.
// Actual encoder supply wiring remains undecided.


// %%%%%%%%%%%%%%%%%%%%% STATES %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

#define IDLE          0
#define CLAMPING      1
#define SETTLING      2
#define SPINNING      3
#define LIMIT_PAUSE   4
#define UNCLAMPING    5
#define COMPLETE      6
#define RECENTERING   7
#define E_STOP_FAULT  8

// Physical "System off" ends when the ESP32 powers up.
byte state = IDLE;

// Selects which path follows UNCLAMPING.
bool recoveringFromLimit = false;

bool faultLatched = false;


// %%%%%%%%%%%%%%%%% ADJUSTABLE SETTINGS %%%%%%%%%%%%%%%%%%%%%%%

// TODO: choose settling duration.
// Zero means this setting is not configured.
const uint32_t SETTLE_TIME_US = 0;

// Your diagram specifies a one-second pause.
const uint32_t LIMIT_PAUSE_US = 1000000;

// TODO: add:
//   Button debounce times
//   Operation timeouts
//   Motor-controller period
//   PID gains
//   Motor speed/position setpoints
//   Current thresholds
//   FSR thresholds
//   Grip confirmation criteria
//   Home/open-position criteria


// %%%%%%%%%%%%%%%%%%%%% INPUT CONDITIONS %%%%%%%%%%%%%%%%%%%%%%

// ReadInputs() will translate physical readings into these
// qualified/cached conditions.
//
// Button press EVENTS use interrupt flags below.

struct MachineInputs {
  // Set true only after all required input paths work.
  bool valid = false;

  bool startButtonDown = false;
  bool eStopActive = false;

  bool topClampOpen = false;
  bool bottomClampOpen = false;

  // Top PID settled at a verified tight fit.
  bool topGripConfirmed = false;

  // Qualified bottom grip.
  // Exact FSR/current decision rule remains pending.
  bool bottomGripConfirmed = false;

  // Qualified lid-release detection.
  bool lidReleased = false;

  bool spinLimitHit = false;
  bool bottomAtHome = false;

  // Timeout for the CURRENT operation.
  bool timeoutExpired = false;

  bool overcurrent = false;
  bool sensorFault = false;

  // Live recovery condition, separate from the fault latch.
  bool faultCleared = false;
};

MachineInputs inputs;


// %%%%%%%%%%%%%%%%%%%%% PERIPHERAL FLAGS %%%%%%%%%%%%%%%%%%%%%%

volatile bool startFlag = false;
volatile bool resetFlag = false;
volatile bool eStopFlag = false;

volatile bool settleTimerFlag = false;
volatile bool pauseTimerFlag = false;
volatile bool controlTickFlag = false;

portMUX_TYPE eventMux = portMUX_INITIALIZER_UNLOCKED;


// %%%%%%%%%%%%%%%%% INTERRUPT SERVICE ROUTINES %%%%%%%%%%%%%%%%

// ISRs only record events quickly.
// Do not read I2C, run PID, or command motors here.

void IRAM_ATTR StartButtonISR() {
  portENTER_CRITICAL_ISR(&eventMux);
  startFlag = true;
  portEXIT_CRITICAL_ISR(&eventMux);
}

void IRAM_ATTR ResetButtonISR() {
  portENTER_CRITICAL_ISR(&eventMux);
  resetFlag = true;
  portEXIT_CRITICAL_ISR(&eventMux);
}

void IRAM_ATTR EStopISR() {
  portENTER_CRITICAL_ISR(&eventMux);
  eStopFlag = true;
  portEXIT_CRITICAL_ISR(&eventMux);
}

void IRAM_ATTR SettleTimerISR() {
  portENTER_CRITICAL_ISR(&eventMux);
  settleTimerFlag = true;
  portEXIT_CRITICAL_ISR(&eventMux);
}

void IRAM_ATTR PauseTimerISR() {
  portENTER_CRITICAL_ISR(&eventMux);
  pauseTimerFlag = true;
  portEXIT_CRITICAL_ISR(&eventMux);
}

void IRAM_ATTR ControlTimerISR() {
  portENTER_CRITICAL_ISR(&eventMux);
  controlTickFlag = true;
  portEXIT_CRITICAL_ISR(&eventMux);
}


// %%%%%%%%%%%%%%%%%%%%% DECLARATIONS %%%%%%%%%%%%%%%%%%%%%%%%%%

void SetupPeripherals();
void SetupCurrentSensors();
void ReadInputs();

bool TakeFlag(volatile bool &flag);
void ClearFlag(volatile bool &flag);
bool IsActiveState();

bool CheckForStartPress();
bool CheckForResetPress();
bool CheckForEStop();

bool CheckForBothClampsOpen();
bool CheckForBothClampsConfirmed();

bool CheckForSafeToStart();
bool CheckForActiveFault();

bool CheckForSettleTimer();
bool CheckForPauseTimer();

bool CheckForLidRelease();
bool CheckForSpinLimit();
bool CheckForStartRelease();
bool CheckForHome();
bool CheckForSafeReset();

void CommandClampsClosedResponse();
void StartSettleTimerResponse();

void StartSpinResponse();
void StopSpinResponse();

void StartLimitPauseResponse();

void OpenClampsResponse();
void StopClampActuatorsResponse();

void StartRecenteringResponse();
void StopRecenteringResponse();

void CancelTimersResponse();
void StopAllOperationsResponse();
void ClearFaultResponse();

void UpdateMotorControllers();


// %%%%%%%%%%%%%%%%%%%%% SETUP %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

void setup() {
  // TODO: establish inactive motor-driver outputs FIRST
  // inside SetupPeripherals().

  SetupPeripherals();

  StopAllOperationsResponse();

  state = IDLE;
}


// %%%%%%%%%%%%%%%%%%%%% MAIN LOOP %%%%%%%%%%%%%%%%%%%%%%%%%%%%%

void loop() {
  ReadInputs();

  // Consume press events every pass.
  // Busy-state presses cannot remain queued for a later cycle.

  const bool startPressed = CheckForStartPress();
  const bool resetPressed = CheckForResetPress();

  // Global transitions take priority over normal transitions.

  if (CheckForEStop() ||
      (IsActiveState() && CheckForActiveFault())) {

    StopAllOperationsResponse();

    faultLatched = true;
    state = E_STOP_FAULT;

    return;
  }

  switch (state) {

    case IDLE:
      if (startPressed && CheckForSafeToStart()) {
        recoveringFromLimit = false;

        CommandClampsClosedResponse();

        state = CLAMPING;
      }
      break;


    case CLAMPING:
      if (CheckForBothClampsConfirmed()) {
        StartSettleTimerResponse();

        state = SETTLING;
      }
      break;


    case SETTLING:
      // Motor 1 continues running throughout this state.

      if (CheckForSettleTimer() &&
          CheckForBothClampsConfirmed()) {

        StartSpinResponse();

        state = SPINNING;
      }
      break;


    case SPINNING:
      // The diagram does not specify simultaneous-event priority.
      // This skeleton gives a limit hit priority over lid release.

      if (CheckForSpinLimit()) {
        recoveringFromLimit = true;

        StopSpinResponse();
        StartLimitPauseResponse();

        state = LIMIT_PAUSE;

      } else if (CheckForLidRelease()) {
        recoveringFromLimit = false;

        StopSpinResponse();
        OpenClampsResponse();

        state = UNCLAMPING;
      }
      break;


    case LIMIT_PAUSE:
      if (CheckForPauseTimer()) {
        OpenClampsResponse();

        state = UNCLAMPING;
      }
      break;


    case UNCLAMPING:
      if (CheckForBothClampsOpen()) {
        StopClampActuatorsResponse();
        CancelTimersResponse();

        if (recoveringFromLimit) {
          StartRecenteringResponse();

          state = RECENTERING;

        } else {
          state = COMPLETE;
        }
      }
      break;


    case COMPLETE:
      if (CheckForStartRelease() &&
          CheckForBothClampsOpen()) {

        state = IDLE;
      }
      break;


    case RECENTERING:
      if (CheckForHome()) {
        StopRecenteringResponse();
        CancelTimersResponse();

        recoveringFromLimit = false;

        state = IDLE;
      }
      break;


    case E_STOP_FAULT:
      // Releasing E-stop alone cannot restart the machine.

      if (resetPressed && CheckForSafeReset()) {
        ClearFaultResponse();

        state = IDLE;
      }
      break;


    default:
      StopAllOperationsResponse();

      faultLatched = true;
      state = E_STOP_FAULT;

      break;
  }

  // The state machine selects behavior.
  // A timer-paced controller performs ongoing motor control.
  //
  // TODO: detect missed control deadlines.

  if (TakeFlag(controlTickFlag) && IsActiveState()) {
    UpdateMotorControllers();
  }
}


// %%%%%%%%%%%%%%%%%%%%% FLAG HELPERS %%%%%%%%%%%%%%%%%%%%%%%%%%

bool TakeFlag(volatile bool &flag) {
  portENTER_CRITICAL(&eventMux);

  const bool happened = flag;
  flag = false;

  portEXIT_CRITICAL(&eventMux);

  return happened;
}

void ClearFlag(volatile bool &flag) {
  portENTER_CRITICAL(&eventMux);

  flag = false;

  portEXIT_CRITICAL(&eventMux);
}


// %%%%%%%%%%%%%%%%%%%%% EVENT CHECKERS %%%%%%%%%%%%%%%%%%%%%%%%

bool IsActiveState() {
  return state == CLAMPING ||
         state == SETTLING ||
         state == SPINNING ||
         state == LIMIT_PAUSE ||
         state == UNCLAMPING ||
         state == RECENTERING;
}

bool CheckForStartPress() {
  // TODO: timer-based debounce.
  // Accept one event per physical release/press cycle,
  // including held-button behavior during power-up.

  return TakeFlag(startFlag);
}

bool CheckForResetPress() {
  // TODO: timer-based debounce.

  return TakeFlag(resetFlag);
}

bool CheckForEStop() {
  const bool pressed = TakeFlag(eStopFlag);

  return pressed || inputs.eStopActive;
}

bool CheckForBothClampsOpen() {
  return inputs.valid &&
         inputs.topClampOpen &&
         inputs.bottomClampOpen;
}

bool CheckForBothClampsConfirmed() {
  return inputs.valid &&
         inputs.topGripConfirmed &&
         inputs.bottomGripConfirmed;
}

bool CheckForSafeToStart() {
  return !faultLatched &&
         !inputs.eStopActive &&
         !inputs.overcurrent &&
         !inputs.sensorFault &&
         !inputs.timeoutExpired &&
         CheckForBothClampsOpen();
}

bool CheckForActiveFault() {
  // ReadInputs() must provide QUALIFIED grip conditions.
  // FSR/current decision rules remain pending.
  //
  // Opening during UNCLAMPING and being open during
  // RECENTERING are expected conditions.

  const bool gripRequired =
      state == SETTLING ||
      state == SPINNING ||
      state == LIMIT_PAUSE;

  const bool gripLost =
      gripRequired && !CheckForBothClampsConfirmed();

  return !inputs.valid ||
         inputs.timeoutExpired ||
         inputs.overcurrent ||
         inputs.sensorFault ||
         gripLost;
}

bool CheckForSettleTimer() {
  return TakeFlag(settleTimerFlag);
}

bool CheckForPauseTimer() {
  return TakeFlag(pauseTimerFlag);
}

bool CheckForLidRelease() {
  return inputs.valid && inputs.lidReleased;
}

bool CheckForSpinLimit() {
  return inputs.valid && inputs.spinLimitHit;
}

bool CheckForStartRelease() {
  return inputs.valid && !inputs.startButtonDown;
}

bool CheckForHome() {
  return inputs.valid && inputs.bottomAtHome;
}

bool CheckForSafeReset() {
  return inputs.valid &&
         !inputs.eStopActive &&
         inputs.faultCleared &&
         !inputs.overcurrent &&
         !inputs.sensorFault &&
         !inputs.timeoutExpired &&
         CheckForBothClampsOpen();
}


// %%%%%%%%%%%%%%%%%%%%% EVENT SERVICES %%%%%%%%%%%%%%%%%%%%%%%%

// Each service issues a command and returns immediately.
//
// Motion continues through the motor controller.
// A later sensor/timer event reports completion.

void CommandClampsClosedResponse() {
  // Motor 1: bottom-clamping phase of the combined mechanism.
  // Motor 2: top clamping.

  // TODO: select closing commands/setpoints.
  // TODO: start clamping timeout.
}

void StartSettleTimerResponse() {
  ClearFlag(settleTimerFlag);

  // CONFIRMED: Motor 1 continues running during SETTLING.
  // Preserve its active command here.

  // TODO: cancel preceding state timeout.
  // TODO: arm a one-shot timer for SETTLE_TIME_US.
  //       Its ISR calls SettleTimerISR().
}

void StartSpinResponse() {
  // Motor 1 is already running and keeps turning.
  // Enter SPINNING monitoring without a stop/restart sequence.

  // TODO: confirm commanded direction/speed.
  // TODO: maintain required grip control.
  // TODO: reset current-drop detection.
  // TODO: acquire/qualify the expected motor load.
  // TODO: start spinning timeout.

  // Low startup current alone must not declare lid release.
}

void StopSpinResponse() {
  // TODO: stop Motor 1 bottom spin.
  // TODO: cancel spin timeout/current-drop detection.
}

void StartLimitPauseResponse() {
  ClearFlag(pauseTimerFlag);

  // TODO: arm a one-shot timer for LIMIT_PAUSE_US.
  //       Its ISR calls PauseTimerISR().

  // Keep both clamps gripping during the pause.
}

void OpenClampsResponse() {
  // TODO: cancel preceding state timers.
  // TODO: select both clamp-opening commands.
  // TODO: start unclamping timeout.
}

void StopClampActuatorsResponse() {
  // TODO: stop both clamp-opening actuators.
  // TODO: disable their control modes.
}

void StartRecenteringResponse() {
  // TODO: select Motor 1 bottom recentering mode.
  // TODO: start recentering timeout.
}

void StopRecenteringResponse() {
  // TODO: stop Motor 1 bottom recentering.
  // TODO: disable its recentering control mode.
}

void CancelTimersResponse() {
  // TODO: stop/disarm state timers.
  // TODO: clear pending hardware alarms FIRST.
  // TODO: reset inputs.timeoutExpired appropriately.

  ClearFlag(settleTimerFlag);
  ClearFlag(pauseTimerFlag);
}

void StopAllOperationsResponse() {
  // TODO: stop every actuator.
  // TODO: disable every motor-control mode.
  //
  // Later control ticks must not reapply an old motor command.

  CancelTimersResponse();
}

void ClearFaultResponse() {
  // Both clamps must already be verified open.
  // TODO: define the physical fault-recovery procedure.
  //
  // No automatic opening or homing is commanded here.

  CancelTimersResponse();

  recoveringFromLimit = false;
  faultLatched = false;
}


// %%%%%%%%%%%%%%%%%%%%% HARDWARE SETUP %%%%%%%%%%%%%%%%%%%%%%%%

void SetupPeripherals() {
  // TODO: assign motor-driver GPIOs.
  // TODO: establish inactive motor-driver outputs FIRST.

  // TODO: configure input modes, active levels, and pulls.

  // TODO: attach external hardware interrupts:
  //   StartButtonISR
  //   ResetButtonISR
  //   EStopISR

  SetupCurrentSensors();

  // TODO: initialize encoders and other sensors.

  // TODO: initialize hardware timers:
  //   Settling: one-shot
  //   Limit pause: one-shot
  //   Motor control: periodic
  //   Button debounce
  //   Operation timeouts

  // Keep inputs.valid false until all required inputs work.
}

void SetupCurrentSensors() {
  const bool i2cStarted =
      Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  motor1CurrentSensorInitialized = false;
  motor2CurrentSensorInitialized = false;

  if (i2cStarted) {
    // Attempt both sensors independently.

    motor1CurrentSensorInitialized =
        inaMotor1.begin(MOTOR1_INA_ADDRESS, &Wire);

    motor2CurrentSensorInitialized =
        inaMotor2.begin(MOTOR2_INA_ADDRESS, &Wire);
  }

  if (!motor1CurrentSensorInitialized ||
      !motor2CurrentSensorInitialized) {

    inputs.sensorFault = true;
  }

  // Successful INA initialization alone does not validate
  // all required machine inputs.
}


// %%%%%%%%%%%%%%%%%%%%% INPUT PROCESSING %%%%%%%%%%%%%%%%%%%%%%

void ReadInputs() {
  // INA260 initialization is implemented.
  // Periodic readings and runtime communication checks are TODO.
  //
  // Adafruit readCurrent() reports milliamps:
  //
  //   inaMotor1.readCurrent()
  //     -> Bottom Motor 1 driver supply current
  //
  //   inaMotor2.readCurrent()
  //     -> Top Motor 2 driver supply current

  // TODO: conversion/averaging settings and sample timing.
  // TODO: communication-failure and stale-reading detection.
  // TODO: populate cached current readings.

  // Bottom force sensor:
  //   Tekscan A301-100
  //   Tekscan FLXLC-A mechanical load concentrator
  //
  // TODO: specify the FSR read circuit and GPIO.
  // TODO: implement the agreed FSR/current decision rules.
  // TODO: calibrate thresholds, hysteresis, and dwell times.

  // TODO: top grip confirmation:
  //   Verified tight-fit target
  //   PID error tolerance
  //   Required dwell time

  // TODO: read/compute:
  //   startButtonDown
  //   eStopActive
  //   topClampOpen
  //   bottomClampOpen
  //   topGripConfirmed
  //   bottomGripConfirmed
  //   lidReleased
  //   spinLimitHit
  //   bottomAtHome
  //   timeoutExpired
  //   overcurrent
  //   sensorFault
  //   faultCleared
  //   valid

  // Bound communication calls so event responses stay prompt.
  // Do not perform I2C reads inside an ISR.
}


// %%%%%%%%%%%%%%%%%%%%% MOTOR CONTROL %%%%%%%%%%%%%%%%%%%%%%%%

void UpdateMotorControllers() {
  // TODO: implement active control modes at a fixed period.
  //
  // Motor 1 is ONE actuator:
  // coordinate its clamping and rotation phases.
  //
  // Commands/setpoints come from response services.

  // TODO: PID as needed.
  // TODO: output limits.
  // TODO: controller disable and integral reset.
  // TODO: DRI0042 direction-change sequencing.

  // Do not run PID inside an ISR.
}

// END OF MAIN SKETCH