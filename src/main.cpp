#include <Arduino.h>
#include <SPI.h>

// ODrive
#include "ODriveCAN.h"
#include <FlexCAN_T4.h>
#include "ODriveFlexCAN.hpp"

// Encoder
#include "spi_encoder.hpp"
#include "encoder.hpp"

//Load cell 
#include "ADS1220.h"

// Lin alg library
#include "eigen.h"
using namespace Eigen;

// Toggle wether motors are on or not
#define MOTORS_ON

// Comm baudrates
#define CAN_BAUDRATE 500000
#define SPI_BAUDRATE 4096000/4
#define SERIAL_BAUDRATE 115200

// ODrive node_id for odrv1
#ifdef MOTORS_ON
#define ODRV1_NODE_ID 1
#define ODRV4_NODE_ID 4
#endif

// Load cell SPI pin definitions
#define CS0 8     // LC0
#define DRDY0 7   // LC0
#define CS1 10    // LC1
#define DRDY1 9   // LC1

#define OFFSET_SAMPLES 500 // Num sample for determining the zero offset of the load cell

#define LC_CAL0 1.12*0.000030944f // Load cell callibration factors (N/tick)
#define LC_CAL1 0.000034725f

#define CLK_PIN 6

// Controller parameters
// Position PID gains are runtime-mutable via the "G:KP=..." / "G:KI=..." /
// "G:KD=..." serial commands (see parser in loop()). See also virtual_mass_inv
// and virtual_damping below for the admittance gains.
#define DT_TORQUE 0.0001f
#define DT_POSITION 0.00025f
#define TENSION_LIMIT 60.0f
#define TENSION_LIMIT_HARD 80.0f
#define GEAR_RATIO 36.0f


// Joint encoder SPI CS pin
#define CS_ENC 0

// Serial Communication
void serialEvent();

/* /////////////////////////////
 * Prototype Functions
 *//////////////////////////////
// ODrive related
#ifdef MOTORS_ON
void onCanMessage(const CanMsg& msg);
bool setupCan();
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data);
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data);
void onTorques(Get_Torques_msg_t& msg, void* user_data);
void onCanMessage(const CanMsg& msg);
void flip_motors_ready();
#endif

// Load cell related
void flip_dready0();
void flip_dready1();

// Encoder related
void flip_enc_ready();

// Controller related
void flip_torque_controller();
void flip_position_controller();

// Fault
void fault();


/* /////////////////////////////
 * Structures
 *//////////////////////////////
 #ifdef MOTORS_ON
struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;  // Pos_Estimate [rev], Vel_Estimate [rev/s]
  bool received_feedback = false;
  Get_Torques_msg_t last_torques;             // Torque_Estimate [Nm], Torque_Target [Nm]
  bool received_torques = false;
};

struct ODriveStatus;

/* /////////////////////////////
 * Object instantiation
 *//////////////////////////////
// Odrive Realated

FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_16> can_intf;
ODriveCAN odrv1(wrap_can_intf(can_intf), ODRV1_NODE_ID); // Standard CAN message ID
ODriveCAN odrv4(wrap_can_intf(can_intf), ODRV4_NODE_ID); // Standard CAN message ID
ODriveCAN* odrives[] = {&odrv1, &odrv4}; // Make sure all ODriveCAN instances are accounted for here
IntervalTimer control_motors;
#endif

// Load cell related
ADS1220 ads0(CS0, DRDY0);
ADS1220 ads1(CS1, DRDY1);

// Encoder related
SPIEncoder Encoder{EncoderReadCmd, SPI1, CS_ENC};
IntervalTimer enc_read;

// Controller related
IntervalTimer torque_controller, position_controller;

/* /////////////////////////////
 * Global vars
 *//////////////////////////////
// ODrive specific data
#ifdef MOTORS_ON
ODriveUserData odrv1_user_data;
ODriveUserData odrv4_user_data;
uint8_t motors_ready = 0;
#endif

// load cell related 
uint8_t dready0 = 0;
uint8_t dready1 = 0;
float force0 = 0;
float force1 = 0;

// Encoder related
uint8_t enc_ready = 0;
float angle = 0.0f;

#ifdef MOTORS_ON
// Control
uint8_t calc_jt_controller = 0;
uint8_t calc_jp_controller = 0;

const float r_j = 0.0045f;
const float r_m = 0.00625;

// Runtime-tunable controller gains (updated via "G:<KEY>=<VALUE>" serial
// commands — see parser in loop()). `volatile` is sufficient because 32-bit
// float stores are atomic on the Teensy 4.1 Cortex-M7, so the 4 kHz position
// controller and 10 kHz torque controller cannot observe a half-written value.
volatile float Kp_pos = 0.5f;                // position PID proportional
volatile float Ki_pos = 2.5f;                // position PID integral
volatile float Kd_pos = 0.0f;                // position PID derivative
volatile float virtual_mass_inv = 120000.0f; // admittance virtual mass inverse
volatile float virtual_damping = 0.04f;      // admittance damping

const float internal_tension = 0.05f;

float pos_j_req_top = 0;
float pos_error_sum_top = 0;
float prev_pos_error = 0;

MatrixXf P(2,2); // Tendon routing matrix + null space
MatrixXf P_inv(2,2); // Tendon routing matrix + null space
#endif

VectorXf torque_j_req(2);
VectorXf tendon_tension_req(2);
VectorXf tendon_tension(2);
VectorXf acc_j_req(2);
VectorXf vel_j_req(2);
VectorXf pos_j_req(2);
VectorXf pos_t_req(2);



// Control mode
uint8_t control_mode = 1;         // 0 = position control, 1 = torque control
float torque_j_req_top = 0.0f;    // joint torque reference from serial [Nm]

// Serial output
uint8_t serial_ready = 0;         // flag set at 1 kHz to trigger telemetry output
uint8_t telemetry_on = 0;         // enabled by P:/T: commands, disabled by X: command
volatile uint32_t serial_timestamp_us = 0;  // µs since prog_start, captured in ISR

// Other
unsigned long start = 0;
unsigned long prog_start = 0;
char cmd_buf[32];                // fixed buffer for incoming serial command
uint8_t cmd_len = 0;
bool stringComplete = false;


/* /////////////////////////////
 * Setup Code
 *//////////////////////////////

void setup() {

  // Configure a clock for the Loadcell ADCs
  pinMode(CLK_PIN, OUTPUT);
  analogWriteFrequency(CLK_PIN, 4096000);
  analogWrite(CLK_PIN, 127);

  // Configure SPI for the Load cells
  SPI.begin();
  SPI.beginTransaction(SPISettings(SPI_BAUDRATE, MSBFIRST, SPI_MODE1));
  ads0.begin();
  ads1.begin();

  Serial.begin(115200);
  // Wait for serial port to open
  while(!Serial){
    delay(10);
  }

  /*
   * Configure the ODrives
   */
  #ifdef MOTORS_ON
  Serial.println("Starting ODrive Control");

  // Register callbacks for heartbeat, encoder feedback, and torques
  odrv1.onFeedback(onFeedback, &odrv1_user_data);
  odrv1.onStatus(onHeartbeat, &odrv1_user_data);
  odrv1.onTorques(onTorques, &odrv1_user_data);

  odrv4.onFeedback(onFeedback, &odrv4_user_data);
  odrv4.onStatus(onHeartbeat, &odrv4_user_data);
  odrv4.onTorques(onTorques, &odrv4_user_data);
  // NOTE: ODrives must be configured via odrivetool to broadcast Get_Torques (CAN 0x01C)
  // cyclically (e.g. odrv0.axis0.config.can.heartbeat_msg_rate_ms). Until configured,
  // last_torques.Torque_Estimate will remain 0.0.

  // Configure and initialize the CAN bus interface. This function depends on
  // your hardware and the CAN stack that you're using.
  if (!setupCan()) {
    Serial.println("CAN failed to initialize: reset required");
    while (true); // spin indefinitely
  }

  Serial.println("Waiting for ODrive 1...");
  while (!odrv1_user_data.received_heartbeat) {
    pumpEvents(can_intf);
    delay(1);
  }

  Serial.println("Waiting for ODrive 4...");
  while (!odrv4_user_data.received_heartbeat) {
    pumpEvents(can_intf);
    delay(1);
  }

  Serial.println("Found all ODrives");

  Serial.println("Enabling closed loop control on ODrive 1...");
  while (odrv1_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
    odrv1.clearErrors();
    delay(1);
    odrv1.setAbsolutePosition(0.0f);
    odrv1.setControllerMode(CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_PASSTHROUGH);
    odrv1.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);

    for (int i = 0; i < 15; ++i) {
      delay(1);
      pumpEvents(can_intf);
    }
  }

  Serial.println("Enabling closed loop control on ODrive 4...");
  while (odrv4_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL) {
    odrv4.clearErrors();
    delay(1);
    odrv4.setAbsolutePosition(0.0f);
    odrv4.setControllerMode(CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_PASSTHROUGH);
    odrv4.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);

    for (int i = 0; i < 15; ++i) {
      delay(1);
      pumpEvents(can_intf);
    }
  }

  // Zero the motor angles on the odrives

  Serial.println("ODrive running!");
  #endif

  /*
   * Configure the Load cells
   */
  Serial.println("Configuring load cells ...");
  ads0.writeRegister(0, 0x6E);
  ads0.writeRegister(1, 0xD4); // 2kHz
  ads0.startConversion();

  ads1.writeRegister(0, 0x5E);
  ads1.writeRegister(1, 0xD4); // 2kHz
  ads1.startConversion();
  Serial.println("Load cells configured");

  // Calibrate the offset of the adc
  ads0.findADCOffset(OFFSET_SAMPLES);
  Serial.println("Calibrated 0");
  ads1.findADCOffset(OFFSET_SAMPLES);
  Serial.println("Calibrated 1");

  #ifdef MOTORS_ON
  /*
   * Configure controller
   */
  P << r_j, -r_j, 
       0.0071f, 0.0071f;

  P_inv << 111.1111, 70.7107,
          -111.1111, 70.7107;

  torque_j_req << 0.0f, internal_tension;
  tendon_tension_req << 0.0f, 0.0f;
  tendon_tension << 0.0f, 0.0f;
  acc_j_req << 0.0f, 0.0f;
  vel_j_req << 0.0f, 0.0f;
  pos_j_req << 0.0f, 0.0f;
  pos_t_req << 0.0f, 0.0f;
  Serial.println("Controller parameters initialized");

  // Start interrupts
  torque_controller.begin(flip_torque_controller, (int)(DT_TORQUE * 1e6));
  position_controller.begin(flip_position_controller, (int)(DT_POSITION * 1e6));
  #endif

  attachInterrupt(digitalPinToInterrupt(DRDY0), flip_dready0, FALLING);
  attachInterrupt(digitalPinToInterrupt(DRDY1), flip_dready1, FALLING);

  enc_read.begin(flip_enc_ready, 500);
  
  #ifdef MOTORS_ON
  control_motors.begin(flip_motors_ready, 1000);
  #endif

  // start the process timer
  prog_start = micros();
  Serial.println("Entering main loop");
  
}


/* /////////////////////////////
 * Main Loop
 *//////////////////////////////

void loop() {
  if (!Serial){
    noInterrupts();

    #ifdef MOTORS_ON
    odrv1.setState(ODriveAxisState::AXIS_STATE_IDLE);
    odrv4.setState(ODriveAxisState::AXIS_STATE_IDLE);
    delay(50);
    #endif

    // Software reset of the teensy
    SCB_AIRCR = 0x05FA0004;
    interrupts();
  }
  
  serialEvent();
  #ifdef MOTORS_ON
  // Parse incoming serial: "P:{float}\n" = position mode, "T:{float}\n" = torque mode
  if (stringComplete) {
    if (cmd_buf[0] == 'P' && cmd_buf[1] == ':') {
      float ref = atof(cmd_buf + 2);
      pos_j_req_top = constrain(ref, -0.26f, 0.26f);
      control_mode = 0;
      telemetry_on = 1;
    } else if (cmd_buf[0] == 'T' && cmd_buf[1] == ':') {
      float ref = atof(cmd_buf + 2);
      torque_j_req_top = constrain(ref, -2.0f, 2.0f);  // ±2 Nm hard limit
      control_mode = 1;
      telemetry_on = 1;
    } else if (cmd_buf[0] == 'X') {
      telemetry_on = 0;
    } else if (cmd_buf[0] == 'G' && cmd_buf[1] == ':') {
      // Gain update: "G:<KEY>=<VALUE>\n"
      // Supported keys: KP, KI, KD, VM (virtual_mass_inv), VB (virtual_damping)
      const char* body = cmd_buf + 2;
      const char* eq = strchr(body, '=');
      if (eq != nullptr) {
        float val = atof(eq + 1);
        if (strncmp(body, "KP", 2) == 0 && val >= 0.0f) {
          Kp_pos = val;
        } else if (strncmp(body, "KI", 2) == 0 && val >= 0.0f) {
          Ki_pos = val;
          pos_error_sum_top = 0.0f;   // reset integrator when Ki is retuned
        } else if (strncmp(body, "KD", 2) == 0 && val >= 0.0f) {
          Kd_pos = val;
        } else if (strncmp(body, "VM", 2) == 0 && val > 0.0f) {
          virtual_mass_inv = val;
        } else if (strncmp(body, "VB", 2) == 0 && val >= 0.0f) {
          virtual_damping = val;
        }
      }
      // Gain updates intentionally do not touch control_mode or telemetry_on,
      // so tuning mid-test does not disturb an ongoing trial.
    } else {
      // Legacy: bare float → position mode
      float ref = atof(cmd_buf);
      pos_j_req_top = constrain(ref, -0.26f, 0.26f);
      control_mode = 0;
      telemetry_on = 1;
    }
    cmd_len = 0;
    stringComplete = false;
  }
  #endif

  if (dready0) {
    force0 = ads0.readDataCallibrated(LC_CAL0);
    tendon_tension(1) = force0;
    if(force0 > TENSION_LIMIT_HARD){
      fault();
    }
    dready0 = 0;
  }

  if (dready1) {
    force1 = ads1.readDataCallibrated(LC_CAL1);
    tendon_tension(0) = force1;
    if(force1 > TENSION_LIMIT_HARD){
      fault();
    }
    dready1 = 0;
  }

  if (enc_ready){
    angle = Encoder.read();
    enc_ready = 0;
  }

  #ifdef MOTORS_ON
  if (calc_jt_controller){
    // Snapshot volatile gains into locals — Eigen cannot bind `volatile float`
    // as a scalar operand, and a single read per tick guarantees a consistent
    // value across the whole expression even if a tuning command lands mid-tick.
    const float Minv = virtual_mass_inv;
    const float B    = virtual_damping;

    // Numerical integration
    pos_j_req += vel_j_req * DT_TORQUE;
    pos_t_req = P.transpose() * pos_j_req;
    vel_j_req += acc_j_req * DT_TORQUE;

    // Control law
    acc_j_req = Minv * (torque_j_req - B*vel_j_req - P*tendon_tension);

    calc_jt_controller = 0;
  }

  if (calc_jp_controller){
    if (control_mode == 0) {
      // Position control: proportional error drives joint torque
        
      float error = (pos_j_req_top - angle);
      float d_error = (error - prev_pos_error) / DT_POSITION;
      prev_pos_error = error;

      pos_error_sum_top += error * DT_POSITION;
      const float integrator_clamp = 0.0015f;
      
      if (pos_error_sum_top > integrator_clamp) {
        pos_error_sum_top = integrator_clamp;
      } else if (pos_error_sum_top < -integrator_clamp){
        pos_error_sum_top = -integrator_clamp;
      }

      torque_j_req(0) = Kp_pos * error + Ki_pos * pos_error_sum_top - Kd_pos * d_error;
    } else {
      // Torque control: joint torque set directly from serial (fingertip force converted by GUI)
      torque_j_req(0) = torque_j_req_top;
    }
    torque_j_req(1) = internal_tension;
    tendon_tension_req = P_inv*torque_j_req;

    if (tendon_tension_req(0) < 2.0f){
      tendon_tension_req(0) = 2.0f;
    } //else if (tendon_tension_req(0) > TENSION_LIMIT){  // The upper limits are slowing down the response and making internal tensions much higher
    //  tendon_tension_req(0) = TENSION_LIMIT;
    //}

    if (tendon_tension_req(1) < 2.0f){
      tendon_tension_req(1) = 2.0f;
    } //else if (tendon_tension_req(1) > TENSION_LIMIT){
      //tendon_tension_req(1) = TENSION_LIMIT;
    //}

    torque_j_req = P*tendon_tension_req;

    calc_jp_controller = 0;
  }

  if (motors_ready){
    pumpEvents(can_intf);

    odrv1.setPosition(
      pos_t_req(0)/r_m * GEAR_RATIO
    );

    odrv4.setPosition(
      -pos_t_req(1)/r_m * GEAR_RATIO
    );

    motors_ready = 0;
  }
  #endif

  // 1 kHz telemetry: time, m1_pos[rev], m4_pos[rev], m1_torque[Nm], m4_torque[Nm],
  //                  tension0[N], tension1[N], joint_angle[rad], mode[P/T]
  #ifdef MOTORS_ON

  if (serial_ready && telemetry_on) {
    // Atomically snapshot the ISR-captured tick timestamp
    noInterrupts();
    uint32_t ts_us = serial_timestamp_us;
    serial_ready = 0;
    interrupts();

    char tx_buf[128];
    int n = snprintf(tx_buf, sizeof(tx_buf),
      "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%c\r\n",
      (float)ts_us * 1e-6f,
      odrv1_user_data.last_feedback.Pos_Estimate,
      odrv4_user_data.last_feedback.Pos_Estimate,
      odrv1_user_data.last_torques.Torque_Estimate,
      odrv4_user_data.last_torques.Torque_Estimate,
      tendon_tension(0),
      tendon_tension(1),
      angle,
      (control_mode == 0 ? pos_j_req_top : torque_j_req_top),
      (control_mode == 0 ? 'P' : 'T')
    );
    Serial.write(tx_buf, n);
  }

  #endif


}

/* //////////////////////////////
 * ODrive Helper Functions
 *///////////////////////////////
#ifdef MOTORS_ON
bool setupCan() {
  can_intf.begin();
  can_intf.setBaudRate(CAN_BAUDRATE);
  can_intf.setMaxMB(16);
  can_intf.enableFIFO();
  can_intf.enableFIFOInterrupt();
  can_intf.onReceive(onCanMessage);
  return true;
}

// Called every time a Heartbeat message arrives from the ODrive
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

// Called every time a feedback message arrives from the ODrive
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Called every time a torques message arrives from the ODrive
void onTorques(Get_Torques_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_torques = msg;
  odrv_user_data->received_torques = true;
}

// Called for every message that arrives on the CAN bus
void onCanMessage(const CanMsg& msg) {
  for (auto odrive: odrives) {
    onReceive(msg, *odrive);
  }
}

 void flip_motors_ready() {
  motors_ready = 1;
  serial_ready = 1;
  serial_timestamp_us = micros() - prog_start;  // freeze the tick time
}

void flip_torque_controller(){
  calc_jt_controller = 1;
}

void flip_position_controller(){
  calc_jp_controller = 1;
}


#endif

/* //////////////////////////////
 * Serial Communication
 *///////////////////////////////
void serialEvent() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (cmd_len < sizeof(cmd_buf) - 1) {
      cmd_buf[cmd_len++] = inChar;
    }
    if (inChar == '\n') {
      cmd_buf[cmd_len] = '\0';
      stringComplete = true;
    }
  }
}

/* //////////////////////////////
 * Load Cell Helper Functions
 *///////////////////////////////
 void flip_dready0() {
  dready0 = 1;
}

void flip_dready1() {
  dready1 = 1;
}

 /* //////////////////////////////
  * Encoder Helper Functions
  */ //////////////////////////////
 void flip_enc_ready(){
  enc_ready = 1;
}

void fault(){
  
  #ifdef MOTORS_ON
  noInterrupts();
  odrv1.setState(ODriveAxisState::AXIS_STATE_IDLE);
  odrv4.setState(ODriveAxisState::AXIS_STATE_IDLE);
  interrupts();
  #endif

  while(1){
    Serial.println("Fault!");
    delay(1000);
  }
  
}