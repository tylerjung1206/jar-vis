/*
 * ME102B jar opener - state-machine skeleton
 *
 * Lecture structure:
 * Interrupt/timer flags
 *     -> Event checkers
 *     -> Response services
 *     -> switch (state)
 *
 * CONFIRMED HARDWARE:
 *
 * Controller:
 *   Adafruit ESP32 Feather V2
 *
 * Motor 1:
 *   Bottom motor
 *   Driver 1: DFRobot DRI0042
 *   Encoder 1
 *   INA260 address: 0x40
 *
 * Motor 2:
 *   Top motor
 *   Driver 2: DFRobot DRI0042
 *   Encoder 2
 *   INA260 address: 0x41
 *
 * Both motors:
 *   Same 12 V, 35 RPM geared DC motor with encoder
 *
 * Shared I2C:
 *   SDA = GPIO22
 *   SCL = GPIO20
 *
 * Power:
 *   Each branch:
 *   12 V -> 5 A fuse -> INA VIN+ -> INA VIN- -> driver supply
 *
 *   INA260 VCC = Feather 3.3 V
 *   Grounds are shared.
 *
 * UNDECIDED:
 *   Motor-driver GPIO assignments
 *   Encoder GPIO assignments
 *   Encoder supply wiring
 *   Button and other sensor GPIO assignments
 *   Timer configuration and ESP32 Arduino core version
 *   PID gains, current thresholds, and operation timeouts
 *
 * Encoder drawing supports 3.3 V or 5 V supply.
 * 3.3 V is recommended for the Feather interface.
 *
 * Complete the remaining TODOs before operating motors.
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

// DRI0042 connections:
//   COM  = signal ground
//   PGND = power return
//   5VO  = 5 V OUTPUT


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

// Remembers which path should follow UNCLAMPING.
bool recoveringFromLimit = false;

bool faultLatched = false;


// %%%%%%%%%%%%%%%%% ADJUSTABLE SETTINGS %%%%%%%%%%%%%%%%%%%%%%%

// TODO: choose settling duration.
// Zero means this setting has not been configured.
const uint32_t SETTLE_TIME_US = 0;

// Your diagram specifies a one-second limit pause.
const uint32_t LIMIT_PAUSE_US = 1000000;

// TODO: add:
//   Button debounce times
//   Operation timeouts
//   Controller period
//   PID gains
//   Current thresholds
//   Grip confirmation thresholds
//   Home and open-position criteria


// %%%%%%%%%%%%%%%%%%%%% INPUTS %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

// ReadInputs() will translate physical readings into these conditions.
//
// These are cached levels/conditions.
// Button press events use the ISR flags below.

struct MachineInputs {
  // Set true only after all required input paths work.
  bool valid = false;

  bool startButtonDown = false;
  bool eStopActive = false;

  bool topClampOpen = false;
  bool bottomClampOpen = false;

  // Top PID has settled at a verified tight fit.
  bool topGripConfirmed = false;

  bool bottomGripConfirmed = false;

  // Qualified current-drop detection.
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

// ISRs record events quickly.
// Do not read I2C, run PID, or command motors inside these ISRs.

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
  // A press during a busy state is discarded so it cannot
  // remain queued and trigger a later cycle or reset.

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
  // TODO: detect missed control deadlines when the actual
  // motor controller is implemented.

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
  // TODO: qualify the captured press with timer-based debounce.
  // Accept one event per physical release/press cycle,
  // including when Start is held during power-up.

  return TakeFlag(startFlag);
}

bool CheckForResetPress() {
  // TODO: qualify the captured press with timer-based debounce.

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
  // Grip must remain confirmed during these states.
  //
  // Intentionally opening during UNCLAMPING and being open
  // during RECENTERING are expected conditions.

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
  // TODO: select both clamp-closing modes/setpoints.
  // TODO: start the clamping timeout.
}

void StartSettleTimerResponse() {
  ClearFlag(settleTimerFlag);

  // TODO: cancel the preceding state timeout.
  // TODO: arm a one-shot timer for SETTLE_TIME_US.
  //       Its ISR calls SettleTimerISR().
  //
  // Keep both grips held.
}

void StartSpinResponse() {
  // TODO: select Motor 1 / bottom-spin mode.
  // TODO: keep required grip control active.
  //
  // TODO: reset the current-drop detector.
  // TODO: acquire/qualify the expected motor load.
  // TODO: start the spinning timeout.
  //
  // A low startup current alone must not declare lid release.
}

void StopSpinResponse() {
  // TODO: stop Motor 1 / bottom spin.
  // TODO: cancel spinning timeout/current-drop detection.
}

void StartLimitPauseResponse() {
  ClearFlag(pauseTimerFlag);

  // TODO: arm a one-shot timer for LIMIT_PAUSE_US.
  //       Its ISR calls PauseTimerISR().
  //
  // Keep both clamps gripping during the pause.
}

void OpenClampsResponse() {
  // TODO: cancel preceding state timers.
  // TODO: select both clamp-opening modes.
  // TODO: start the unclamping timeout.
  //
  // Grip loss is expected during UNCLAMPING.
}

void StopClampActuatorsResponse() {
  // TODO: stop both clamp-opening actuators.
  // TODO: disable their control modes.
}

void StartRecenteringResponse() {
  // TODO: select Motor 1 / bottom recentering mode.
  // TODO: start the recentering timeout.
}

void StopRecenteringResponse() {
  // TODO: stop Motor 1 / bottom recentering.
  // TODO: disable its recentering control mode.
}

void CancelTimersResponse() {
  // TODO: stop/disarm state timers.
  // TODO: clear pending hardware alarms BEFORE clearing flags.
  // TODO: reset inputs.timeoutExpired appropriately.
  //
  // The periodic controller timer can remain running.
  // Motion modes must be disabled when the machine is stopped.

  ClearFlag(settleTimerFlag);
  ClearFlag(pauseTimerFlag);
}

void StopAllOperationsResponse() {
  // TODO: stop every actuator.
  // TODO: disable every motor-control mode.
  //
  // A later control tick must not reapply an old command.

  CancelTimersResponse();
}

void ClearFaultResponse() {
  // The diagram requires both clamps to be verified open
  // before accepting Reset.
  //
  // TODO: define the physical recovery procedure after a fault.
  // No automatic opening or homing is commanded here.

  CancelTimersResponse();

  recoveringFromLimit = false;
  faultLatched = false;
}


// %%%%%%%%%%%%%%%%%%%%% HARDWARE SETUP %%%%%%%%%%%%%%%%%%%%%%%%

void SetupPeripherals() {
  // TODO: assign motor-driver GPIOs.
  // TODO: initialize motor-driver outputs to inactive FIRST.
  //
  // Complete that step before connecting powered drivers
  // to this sketch.

  // TODO: configure input modes and active levels.
  // TODO: configure pull-up/pull-down wiring.

  // TODO: attach external hardware interrupts as appropriate:
  //   StartButtonISR
  //   EStopISR
  //   ResetButtonISR

  SetupCurrentSensors();

  // TODO: initialize encoders.
  // TODO: initialize any analog or additional digital sensors.

  // TODO: initialize hardware timers using the API for
  //       the installed ESP32 Arduino core.
  //
  // Timer requirements:
  //   Settling timer: one-shot
  //   Limit-pause timer: one-shot
  //   Motor-controller timer: periodic
  //   Button debounce timing
  //   Operation timeout timing

  // Keep inputs.valid false until all required input paths
  // have been initialized and verified.
}

void SetupCurrentSensors() {
  const bool i2cStarted =
      Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  motor1CurrentSensorInitialized = false;
  motor2CurrentSensorInitialized = false;

  if (i2cStarted) {
    // Separate calls attempt both sensors even if one fails.

    motor1CurrentSensorInitialized =
        inaMotor1.begin(MOTOR1_INA_ADDRESS, &Wire);

    motor2CurrentSensorInitialized =
        inaMotor2.begin(MOTOR2_INA_ADDRESS, &Wire);
  }

  if (!motor1CurrentSensorInitialized ||
      !motor2CurrentSensorInitialized) {

    inputs.sensorFault = true;
  }

  // Successful INA260 initialization alone does not mean
  // all required machine inputs are valid.
}


// %%%%%%%%%%%%%%%%%%%%% INPUT PROCESSING %%%%%%%%%%%%%%%%%%%%%%

void ReadInputs() {
  // INA260 initialization is implemented.
  //
  // Periodic readings and runtime communication checks
  // remain TODO.
  //
  // Adafruit readCurrent() reports milliamps:
  //
  //   inaMotor1.readCurrent()
  //     -> Bottom Motor 1 driver supply current
  //
  //   inaMotor2.readCurrent()
  //     -> Top Motor 2 driver supply current
  //
  // Do not perform I2C reads inside an ISR.

  // TODO: select conversion and averaging settings.
  // TODO: select a timer-paced sampling rate.
  // TODO: check transfer failures and stale data.
  // TODO: populate cached current readings.

  // TODO: read/cache button and other sensor levels.

  // TODO: compute topGripConfirmed using:
  //   A verified tight-fit target
  //   PID error tolerance
  //   Required dwell time

  // TODO: compute bottomGripConfirmed using its sensor.

  // TODO: determine:
  //   topClampOpen
  //   bottomClampOpen
  //   spinLimitHit
  //   bottomAtHome
  //   lidReleased
  //   overcurrent
  //   timeoutExpired
  //   faultCleared

  // TODO: define filtering/hysteresis for noisy analog signals.

  // Sensor failures or stale readings must invalidate inputs
  // or set inputs.sensorFault.

  // Bound communication calls so the loop can promptly
  // service other events.
}


// %%%%%%%%%%%%%%%%%%%%% MOTOR CONTROL %%%%%%%%%%%%%%%%%%%%%%%%

void UpdateMotorControllers() {
  // TODO: implement active motor-control modes at a fixed
  //       timer-defined period.
  //
  // Commands/setpoints come from the response services.
  //
  // TODO: implement PID as needed.
  // TODO: enforce output limits.
  // TODO: handle controller disable and integral reset.
  // TODO: implement the DRI0042 direction-change sequence.
  //
  // Do not run PID inside an ISR.
}