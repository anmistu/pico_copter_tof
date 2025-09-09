//control.cpp
//
//pull request


#include "control.hpp"
#include "modules/tof/tof_bridge.hpp"
#include "modules/tof/alt_hold.hpp"

// ===== CH5-based Altitude Hold (logging button) =====

/*------------------------------------------------------------------------------
  仕様（CH5＝Loggingボタンの間だけ高度ホールド）
  更新日: 2025-09-09

  ■目的
    - 通常は完全手動で飛行。
    - 任意の高さで CH5（ログ開始）を ON にした瞬間の ToF 高さを SP として記録し、
      その間だけ ±5 cm の範囲で高度ホールドする。
    - CH5 を OFF に戻すと高度制御を中断し、直ちに手動に復帰する。

  ■操作手順（パイロット）
    1) アーミング解除 → スロットルで任意の高さまで上昇（完全手動）。
    2) 任意の高さで CH5 を ON → ログ開始と同時に高度ホールド開始（SP＝その瞬間の ToF）。
    3) CH5 を OFF → ログ停止＆高度ホールド解除（完全手動へ即復帰）。

  ■セーフティ
    - スロットル最下限（THR_STOP）では motor_stop() を実行し、各 PID をリセットした上で復帰。
    - ToF の安定性をカウンタで判定：
        TOF_STABLE_ON_TICKS = 200（0.5s 連続で有効→安定）
        TOF_STABLE_OFF_TICKS = 80（0.2s 欠落で不安定→解除）
      ※ 不安定時はホールドに入らない／解除する。
    - 出力 Duty は [Disable_duty, 0.95] にクリップ。
      （過大推力や過小推力による暴走／停止を抑止）

  ■ホールド制御
    - CH5 立ち上がりで SP=ToF 現在値を保存し、AltHoldPID（s_altpid）で
      T_ref に微小補正を加える（±5cm デッドバンド）。
    - CH5 立ち下がりで AltHoldPID をリセットし手動に復帰。

  ■ログ
    - logging() で 1 サンプルあたり DATANUM 列をメモリに保存。
    - 末尾列として ToF の現在値（mm）を追加済み。
      → DATANUM は 39（ToF_mm を含む）。

  ■調整パラメータ（本ファイル内）
    - ALT_DEADBAND_MM：±5cm 幅（既定 50）
    - TOF_STABLE_ON_TICKS / TOF_STABLE_OFF_TICKS：ToF 安定判定閾値
    - Disable_duty / Flight_duty / Duty 上限（0.95）：推力レンジ
    - AltHoldPID のゲイン：modules/tof/alt_hold.hpp を参照
------------------------------------------------------------------------------*/
#include <cstdint>

static bool     g_alt_hold_active = false;   // CH5=ON の間だけ高度ホールド
static int      g_ch5_prev        = 0;       // CH5の立上がり/立下がり検出
static uint16_t g_hold_sp_mm      = 500;     // 立上り時に採用するSP[mm]
static float    g_hold_Tref_base  = 0.0f;    // 立上り時の推力基準[V]
static int      g_tof_ok_count    = 0;
static int      g_tof_ng_count    = 0;
static bool     g_tof_stable      = false;

static constexpr int   ALT_DEADBAND_MM      = 50;    // ±5cm
static constexpr int   TOF_STABLE_ON_TICKS  = 200;   // 0.5s @400Hz
static constexpr int   TOF_STABLE_OFF_TICKS = 80;    // 0.2s @400Hz

// --- Crossfade / Safety additions ---
static float    g_last_duty        = 0.0f;   // 前回 duty（スルーレート用）
static float    g_vz_ema_mm_s      = 0.0f;   // 垂直速度のEMA [mm/s]
static uint16_t g_last_z_mm        = 0;      // 前回高さ

static int      g_hold_ramp_ticks  = 0;      // PID出力 漸増カウンタ
static int      g_hold_blend_ticks = 0;      // 手動→自動 クロスフェード用

static constexpr int   HOLD_RAMP_TICKS   = 200;      // 0.5s @400Hz
static constexpr int   HOLD_BLEND_TICKS  = 280;      // 0.7s @400Hz
static constexpr float MAX_DU_DUTY       = 0.05f;    // PID補正上限 ±5% duty
static constexpr float DUTY_SLEW_PER_SEC = 0.20f;    // 出力スルーレート duty/s
static constexpr float DUTY_SLEW_STEP    = DUTY_SLEW_PER_SEC / 400.0f;

static constexpr float  CAPTURE_VEL_MAX_MM_S = 150.0f; // 捕捉時の最大垂直速度
static constexpr float  BASE_BLEND_ALPHA     = 0.20f;  // ベース推力: hover_T と手動のブレンド率



//Sensor data
float Ax,Ay,Az,Wp,Wq,Wr,Mx,My,Mz,Mx0,My0,Mz0,Mx_ave,My_ave,Mz_ave;
float Acc_norm=0.0;

//Times
float Elapsed_time=0.0;
uint32_t S_time=0,E_time=0,D_time=0,S_time2=0,E_time2=0,D_time2=0;

//Counter
uint8_t AngleControlCounter=0;
uint16_t RateControlCounter=0;
uint16_t BiasCounter=0;
uint16_t LedBlinkCounter=0;

//Control 
float FR_duty, FL_duty, RR_duty, RL_duty;
float P_com, Q_com, R_com;
float T_ref;
float Pbias=0.0,Qbias=0.0,Rbias=0.0;
float Phi_bias=0.0,Theta_bias=0.0,Psi_bias=0.0;  
float Phi,Theta,Psi;
float Phi_ref=0.0,Theta_ref=0.0,Psi_ref=0.0;
float Elevator_center=0.0, Aileron_center=0.0, Rudder_center=0.0;
float Pref=0.0,Qref=0.0,Rref=0.0;
const float Phi_trim   = 0.01;
const float Theta_trim = 0.02;
const float Psi_trim   = 0.0;

//Extended Kalman filter 
Matrix<float, 7 ,1> Xp = MatrixXf::Zero(7,1);
Matrix<float, 7 ,1> Xe = MatrixXf::Zero(7,1);
Matrix<float, 6 ,1> Z = MatrixXf::Zero(6,1);
Matrix<float, 3, 1> Omega_m = MatrixXf::Zero(3, 1);
Matrix<float, 3, 1> Oomega;
Matrix<float, 7, 7> P;
Matrix<float, 6, 6> Q;// = MatrixXf::Identity(3, 3)*0.1;
Matrix<float, 6, 6> R;// = MatrixXf::Identity(6, 6)*0.0001;
Matrix<float, 7 ,6> G;
Matrix<float, 3 ,1> Beta;

//Log
uint16_t LogdataCounter=0;
uint8_t Logflag=0;
volatile uint8_t Logoutputflag=0;
float Log_time=0.0;
const uint8_t DATANUM=39; //Log Data Number
const uint32_t LOGDATANUM=48000;
float Logdata[LOGDATANUM]={0.0};

//State Machine
uint8_t LockMode=0;
float Disable_duty =0.10;
float Flight_duty  =0.18;//0.2/////////////////
uint8_t OverG_flag = 0;

//PID object and etc.
Filter acc_filter;
PID p_pid;
PID q_pid;
PID r_pid;
PID phi_pid;
PID theta_pid;
PID psi_pid;

void loop_400Hz(void);
void rate_control(void);
void sensor_read(void);
void angle_control(void);
void output_data(void);
void output_sensor_raw_data(void);
void kalman_filter(void);
void logging(void);
void motor_stop(void);
uint8_t lock_com(void);
uint8_t logdata_out_com(void);
void printPQR(void);

#define AVERAGE 2000
#define KALMANWAIT 6000

//Main loop
//This function is called from PWM Intrupt on 400Hz.
void loop_400Hz(void)
{
  static uint8_t led=1;
  S_time=time_us_32();
  
  //割り込みフラグリセット
  pwm_clear_irq(3);


  if (Arm_flag==0)
  {
      //motor_stop();
      Elevator_center = 0.0;
      Aileron_center = 0.0;
      Rudder_center = 0.0;
      Pbias = 0.0;
      Qbias = 0.0;
      Rbias = 0.0;
      Phi_bias = 0.0;
      Theta_bias = 0.0;
      Psi_bias = 0.0;
      return;
  }
  else if (Arm_flag==1)
  {
    motor_stop();
    //Gyro Bias Estimate
    if (BiasCounter < AVERAGE)
    {
      //Sensor Read
      sensor_read();
      Aileron_center  += Chdata[3];
      Elevator_center += Chdata[1];
      Rudder_center   += Chdata[0];
      Pbias += Wp;
      Qbias += Wq;
      Rbias += Wr;
      Mx_ave += Mx;
      My_ave += My;
      Mz_ave += Mz;
      BiasCounter++;
      return;
    }
    else if(BiasCounter<KALMANWAIT)
    {
      //Sensor Read
      sensor_read();
      if(BiasCounter == AVERAGE)
      {
        Elevator_center = Elevator_center/AVERAGE;
        Aileron_center  = Aileron_center/AVERAGE;
        Rudder_center   = Rudder_center/AVERAGE;
        Pbias = Pbias/AVERAGE;
        Qbias = Qbias/AVERAGE;
        Rbias = Rbias/AVERAGE;
        Mx_ave = Mx_ave/AVERAGE;
        My_ave = My_ave/AVERAGE;
        Mz_ave = Mz_ave/AVERAGE;

        Xe(4,0) = Pbias;
        Xe(5,0) = Qbias;
        Xe(6,0) = Rbias;
        Xp(4,0) = Pbias;
        Xp(5,0) = Qbias;
        Xp(6,0) = Rbias;
        MN = Mx_ave;
        ME = My_ave;
        MD = Mz_ave;
      }
      
      AngleControlCounter++;
      if(AngleControlCounter==4)
      {
        AngleControlCounter=0;
        sem_release(&sem);
      
      }
      Phi_bias   += Phi;
      Theta_bias += Theta;
      Psi_bias   += Psi;
      BiasCounter++;
      return;
    }
    else
    {
      Arm_flag = 3;
      Phi_bias   = Phi_bias/KALMANWAIT;
      Theta_bias = Theta_bias/KALMANWAIT;
      Psi_bias   = Psi_bias/KALMANWAIT;
      return;
    }
  }
  else if( Arm_flag==2)
  {
    if(LockMode==2)
    {
      if(lock_com()==1)
      {
        LockMode=3;//Disenable Flight
        led=0;
        gpio_put(LED_PIN,led);
        return;
      }
      //Goto Flight
    }
    else if(LockMode==3)
    {
      if(lock_com()==0){
        LockMode=0;
        Arm_flag=3;
      }
      return;
    }
    //LED Blink
    gpio_put(LED_PIN, led);
    if(Logflag==1&&LedBlinkCounter<100){
      LedBlinkCounter++;
    }
    else
    {
      LedBlinkCounter=0;
      led=!led;
    }
   
    //Rate Control (400Hz)
    rate_control();
   
    if(AngleControlCounter==4)
    {
      AngleControlCounter=0;
      //Angle Control (100Hz)
      sem_release(&sem);
    }
    AngleControlCounter++;
  }
  else if(Arm_flag==3)
  {
    motor_stop();
    OverG_flag = 0;
    if(LedBlinkCounter<10){
      gpio_put(LED_PIN, 1);
      LedBlinkCounter++;
    }
    else if(LedBlinkCounter<100)
    {
      gpio_put(LED_PIN, 0);
      LedBlinkCounter++;
    }
    else LedBlinkCounter=0;
    
    //Get Stick Center 
    Aileron_center  = Chdata[3];
    Elevator_center = Chdata[1];
    Rudder_center   = Chdata[0];
  
    if(LockMode==0)
    {
      if( lock_com()==1)
      {
        LockMode=1;
        return;
      }
      //Wait  output log
    }
    else if(LockMode==1)
    {
      if(lock_com()==0)
      {
        LockMode=2;//Enable Flight
        Arm_flag=2;
      }
      return;
    }

    if(logdata_out_com()==1)
    {
      Arm_flag=4;
      return;
    }
  }
  else if(Arm_flag==4)
  {
    motor_stop();
    Logoutputflag=1;
    //LED Blink
    gpio_put(LED_PIN, led);
    if(LedBlinkCounter<400){
      LedBlinkCounter++;
    }
    else
    {
      LedBlinkCounter=0;
      led=!led;
    }
  }
  E_time=time_us_32();
  D_time=E_time-S_time;
}

void control_init(void)
{
  acc_filter.set_parameter(0.005, 0.0025);
  //Rate control
  p_pid.set_parameter( 1.7, 0.15, 0.020, 0.015, 0.0025);
  q_pid.set_parameter( 1.7, 0.15, 0.020, 0.015, 0.0025);
  r_pid.set_parameter(12.0, 0.5, 0.008, 0.015, 0.0025);//9.4
  //Angle control
  phi_pid.set_parameter  ( 5.5, 9.5, 0.005, 0.018, 0.01);//6.0
  theta_pid.set_parameter( 5.5, 9.5, 0.005, 0.018, 0.01);//6.0
  psi_pid.set_parameter  ( 0.0, 10.0, 0.010, 0.03, 0.01);
  //p_pid.set_parameter(3.3656, 0.1, 0.0112, 0.01, 0.0025);
  //q_pid.set_parameter(3.8042, 0.1, 0.0111, 0.01, 0.0025);
  //r_pid.set_parameter(9.4341, 0.11, 0.0056, 0.01, 0.0025);
  //Angle control
  //phi_pid.set_parameter  ( 9.0   , 0.07, 0.0352,  0.01, 0.01);
  //theta_pid.set_parameter( 8.5583, 0.1 , 0.0552,  0.01, 0.01);
  //psi_pid.set_parameter  ( 9.0256, 0.11, 0.0034,  0.01, 0.01);
}

uint8_t lock_com(void)
{
  static uint8_t chatta=0,state=0;
  if( Chdata[2]<CH3MIN+80 
   && Chdata[0]>CH1MAX-80
   && Chdata[3]<CH4MIN+80 
   && Chdata[1]>CH2MAX-80)
  { 
    chatta++;
    if(chatta>50){
      chatta=50;
      state=1;
    }
  }
  else 
  {
    chatta=0;
    state=0;
  }

  return state;

}

uint8_t logdata_out_com(void)
{
  static uint8_t chatta=0,state=0;
  if( Chdata[4]<(CH5MAX+CH5MIN)*0.5 
   && Chdata[2]<CH3MIN+80 
   && Chdata[0]<CH1MIN+80
   && Chdata[3]>CH4MAX-80 
   && Chdata[1]>CH2MAX-80)
  {
    chatta++;
    if(chatta>50){
      chatta=50;
      state=1;
    }
  }
  else 
  {
    chatta=0;
    state=0;
  }

  return state;
}

void motor_stop(void)
{
  set_duty_fr(0.0);
  set_duty_fl(0.0);
  set_duty_rr(0.0);
  set_duty_rl(0.0);
}

static AltHoldPID s_altpid;
static const uint16_t ALT_SP_MM = 500; // 50 cm
static const float kCTRL_DT = 0.0025f; // 400Hz
static uint16_t g_z_log = 0; // ログ用 ToF 高さ値

void rate_control(void)
{
tof_poll();
sensor_read();


// ===== 安全ゲート：スロットル最下限では必ず停止（即時リターン） =====
static bool thr_enable = false; // スロットルが「開始閾値」を一度越えたか
const uint16_t THR_STOP = CH3MIN + 10; // 停止判定（最下限）
const uint16_t THR_START = CH3MIN + 120; // 開始判定（ヒステリシス上側）
const uint16_t thr = Chdata[2]; // スロットル生値


const bool thr_low = (thr <= THR_STOP);
const bool thr_high = (thr >= THR_START);

// スロットル最下限 → motor_stop + 状態リセット
if (thr_low) {
thr_enable = false;
T_ref = 0.0f;
motor_stop();
p_pid.reset(); q_pid.reset(); r_pid.reset();
s_altpid.reset();
Pref = Qref = Rref = 0.0f;
return;
}


// スロットル再上昇 → 一度だけ制御開始を許可
if (!thr_enable && thr_high) {
thr_enable = true;
s_altpid.reset();
}


// 有効化されていなければ motor_stop 継続
if (!thr_enable) {
T_ref = 0.0f;
motor_stop();
return;
}


// ===== ここから通常制御 =====
float p_rate = Wp - Pbias;
float q_rate = Wq - Qbias;
float r_rate = Wr - Rbias;


float p_ref = Pref;
float q_ref = Qref;
float r_ref = Rref;



uint16_t z_mm = 0;
const bool z_ok = tof_read_valid(&z_mm);
g_z_log = z_mm;
// 垂直速度の簡易EMA（zが有効なときのみ更新）
if (z_ok) {
  float vz_inst = ((int)z_mm - (int)g_last_z_mm) * 400.0f; // mm/s
  g_vz_ema_mm_s = 0.9f * g_vz_ema_mm_s + 0.1f * vz_inst;
  g_last_z_mm = z_mm;
}


// === Manual baseline thrust from throttle (same as "manual" base) ===
{
  float thr_span = (float)(CH3MAX - CH3MIN);
  float thr_norm = ((float)Chdata[2] - (float)CH3MIN) / (thr_span > 1.0f ? thr_span : 1.0f);
  if (thr_norm < 0.0f) thr_norm = 0.0f;
  if (thr_norm > 1.0f) thr_norm = 1.0f;
  // manual base: 0.6 * Vbat * normalized throttle
  T_ref = 0.6f * BATTERY_VOLTAGE * thr_norm;
}

// === ToF stability counters ===
if (z_ok) {
  g_tof_ok_count++;
  g_tof_ng_count = 0;
  if (!g_tof_stable && g_tof_ok_count >= TOF_STABLE_ON_TICKS) g_tof_stable = true;
} else {
  g_tof_ng_count++;
  if (g_tof_stable && g_tof_ng_count >= TOF_STABLE_OFF_TICKS) g_tof_stable = false;
}

// === CH5 (logging) state ===
const int ch5_now = (Chdata[4] > (int)((CH5MAX+CH5MIN)*0.5)) ? 1 : 0;


// Rising edge: start hold (capture SP & base thrust)
// 仕様: 手順(2) CH5 ON でホールド開始（SP=ToF）
if (g_ch5_prev == 0 && ch5_now == 1) {
  if (z_ok && g_tof_stable && (g_vz_ema_mm_s < CAPTURE_VEL_MAX_MM_S) && (g_vz_ema_mm_s > -CAPTURE_VEL_MAX_MM_S)) {
    g_hold_sp_mm = z_mm;
    const float hover_T = BATTERY_VOLTAGE * Flight_duty;
    // ベース推力は hover_T と現T_ref のブレンド（段差低減）
    g_hold_Tref_base = (1.0f - BASE_BLEND_ALPHA) * hover_T + BASE_BLEND_ALPHA * T_ref;
    g_alt_hold_active = true;
    g_hold_ramp_ticks = 0;
    g_hold_blend_ticks = 0;
    s_altpid.reset();
  } else {
    g_alt_hold_active = false;
  }
}

// Falling edge: stop hold (back to manual)
// 仕様: 手順(3) CH5 OFF でホールド解除→手動復帰
if (g_ch5_prev == 1 && ch5_now == 0) {
  g_alt_hold_active = false;
  s_altpid.reset();
}
g_ch5_prev = ch5_now;


// === If holding, output = crossfade(manual, controller) ===
if (g_alt_hold_active && z_ok && g_tof_stable) {
  // Controller side（duty_ctrl）
  uint16_t sp = g_hold_sp_mm;
  if ((int)z_mm > (int)sp - ALT_DEADBAND_MM && (int)z_mm < (int)sp + ALT_DEADBAND_MM) {
    sp = z_mm; // deadband: zero error
  }
  float du_duty = s_altpid.update(sp, z_mm, kCTRL_DT); // du as duty increment
  // ramp-in & clamp
  float ramp = (g_hold_ramp_ticks < HOLD_RAMP_TICKS) ? (float)g_hold_ramp_ticks / (float)HOLD_RAMP_TICKS : 1.0f;
  if (g_hold_ramp_ticks < HOLD_RAMP_TICKS) g_hold_ramp_ticks++;
  du_duty *= ramp;
  if (du_duty >  MAX_DU_DUTY) du_duty =  MAX_DU_DUTY;
  if (du_duty < -MAX_DU_DUTY) du_duty = -MAX_DU_DUTY;

  float duty_ctrl = g_hold_Tref_base / BATTERY_VOLTAGE + du_duty;
  float duty_min = Disable_duty, duty_max = 0.95f;
  if (duty_ctrl < duty_min) duty_ctrl = duty_min;
  if (duty_ctrl > duty_max) duty_ctrl = duty_max;

  // Manual side（duty_manual）
  float thr_span = (float)(CH3MAX - CH3MIN);
  float thr_norm = ((float)Chdata[2] - (float)CH3MIN) / (thr_span > 1.0f ? thr_span : 1.0f);
  if (thr_norm < 0.0f) thr_norm = 0.0f;
  if (thr_norm > 1.0f) thr_norm = 1.0f;
  float duty_manual = 0.6f * thr_norm;
  if (duty_manual < duty_min) duty_manual = duty_min;
  if (duty_manual > duty_max) duty_manual = duty_max;

  // Crossfade: w goes 0→1 after CH5 ON
  float w = (g_hold_blend_ticks < HOLD_BLEND_TICKS) ? (float)g_hold_blend_ticks / (float)HOLD_BLEND_TICKS : 1.0f;
  if (g_hold_blend_ticks < HOLD_BLEND_TICKS) g_hold_blend_ticks++;

  float duty_cmd = (1.0f - w) * duty_manual + w * duty_ctrl;

  // Slew-limit & apply
  float delta = duty_cmd - g_last_duty;
  if (delta > DUTY_SLEW_STEP) delta = DUTY_SLEW_STEP;
  if (delta < -DUTY_SLEW_STEP) delta = -DUTY_SLEW_STEP;
  g_last_duty += delta;

  T_ref = g_last_duty * BATTERY_VOLTAGE;
} else {
  // Manual path: keep last_duty in sync & reset blend for next time
  float thr_span = (float)(CH3MAX - CH3MIN);
  float thr_norm = ((float)Chdata[2] - (float)CH3MIN) / (thr_span > 1.0f ? thr_span : 1.0f);
  if (thr_norm < 0.0f) thr_norm = 0.0f;
  if (thr_norm > 1.0f) thr_norm = 1.0f;
  float duty_manual = 0.6f * thr_norm;
  float duty_min = Disable_duty, duty_max = 0.95f;
  if (duty_manual < duty_min) duty_manual = duty_min;
  if (duty_manual > duty_max) duty_manual = duty_max;
  g_last_duty = duty_manual;
  g_hold_blend_ticks = 0;
  T_ref = g_last_duty * BATTERY_VOLTAGE;
}

float p_err = p_ref - p_rate;
float q_err = q_ref - q_rate;
float r_err = r_ref - r_rate;


P_com = p_pid.update(p_err);
Q_com = q_pid.update(q_err);
R_com = r_pid.update(r_err);


FR_duty = (T_ref +(-P_com +Q_com -R_com)*0.25)*0.0901;
FL_duty = (T_ref +( P_com +Q_com +R_com)*0.25)*0.0901;
RR_duty = (T_ref +(-P_com -Q_com +R_com)*0.25)*0.0901;
RL_duty = (T_ref +( P_com -Q_com -R_com)*0.25)*0.0901;


float minimum_duty = Disable_duty;
const float maximum_duty = 0.95f;


if (FR_duty < minimum_duty) FR_duty = minimum_duty;
if (FR_duty > maximum_duty) FR_duty = maximum_duty;
if (FL_duty < minimum_duty) FL_duty = minimum_duty;
if (FL_duty > maximum_duty) FL_duty = maximum_duty;
if (RR_duty < minimum_duty) RR_duty = minimum_duty;
if (RR_duty > maximum_duty) RR_duty = maximum_duty;
if (RL_duty < minimum_duty) RL_duty = minimum_duty;
if (RL_duty > maximum_duty) RL_duty = maximum_duty;


if (T_ref/BATTERY_VOLTAGE < Disable_duty) {
motor_stop();
p_pid.reset(); q_pid.reset(); r_pid.reset();
Pref = Qref = Rref = 0.0f;
Aileron_center = Chdata[3];
Elevator_center = Chdata[1];
Rudder_center = Chdata[0];
Phi_bias = Phi;
Theta_bias = Theta;
Psi_bias = Psi;
} else {
if (OverG_flag==0){
set_duty_fr(FR_duty);
set_duty_fl(FL_duty);
set_duty_rr(RR_duty);
set_duty_rl(RL_duty);
} else {
motor_stop();
}
}
}
 
  //printf("\n");

  //printf("%12.5f %12.5f %12.5f %12.5f %12.5f %12.5f %12.5f %12.5f\n", 
  //    Elapsed_time, fr_duty, fl_duty, rr_duty, rl_duty, p_rate, q_rate, r_rate);
  //printf("%12.5f %12.5f %12.5f %12.5f %12.5f %12.5f %12.5f\n", 
  //    Elapsed_time, p_com, q_com, r_com, p_ref, q_ref, r_ref);
  //printf("%12.5f %12.5f %12.5f %12.5f %12.5f %12.5f %12.5f\n", 
  //    Elapsed_time, Phi, Theta, Psi, Phi_bias, Theta_bias, Psi_bias);
  //Elapsed_time = Elapsed_time + 0.0025;
  //Logging
  //logging();


void angle_control(void)
{
  float phi_err,theta_err,psi_err;
  float q0,q1,q2,q3;
  float e23,e33,e13,e11,e12;
  while(1)
  {
    sem_acquire_blocking(&sem);
    sem_reset(&sem, 0);
    S_time2=time_us_32();
    kalman_filter();
    q0 = Xe(0,0);
    q1 = Xe(1,0);
    q2 = Xe(2,0);
    q3 = Xe(3,0);
    e11 = q0*q0 + q1*q1 - q2*q2 - q3*q3;
    e12 = 2*(q1*q2 + q0*q3);
    e13 = 2*(q1*q3 - q0*q2);
    e23 = 2*(q2*q3 + q0*q1);
    e33 = q0*q0 - q1*q1 - q2*q2 + q3*q3;
    Phi = atan2(e23, e33);
    Theta = atan2(-e13, sqrt(e23*e23+e33*e33));
    Psi = atan2(e12,e11);

    //Get angle ref 
    Phi_ref   = Phi_trim   + 0.3 *M_PI*(float)(Chdata[3] - (CH4MAX+CH4MIN)*0.5)*2/(CH4MAX-CH4MIN);
    Theta_ref = Theta_trim + 0.3 *M_PI*(float)(Chdata[1] - (CH2MAX+CH2MIN)*0.5)*2/(CH2MAX-CH2MIN);
    Psi_ref   = Psi_trim   + 0.8 *M_PI*(float)(Chdata[0] - (CH1MAX+CH1MIN)*0.5)*2/(CH1MAX-CH1MIN);

    //Error
    phi_err   = Phi_ref   - (Phi   - Phi_bias);
    theta_err = Theta_ref - (Theta - Theta_bias);
    psi_err   = Psi_ref   - (Psi   - Psi_bias);
    
    //PID Control
    if (T_ref/BATTERY_VOLTAGE < Flight_duty)
    {
      Pref=0.0;
      Qref=0.0;
      Rref=0.0;
      phi_pid.reset();
      theta_pid.reset();
      psi_pid.reset();
      Aileron_center  = Chdata[3];
      Elevator_center = Chdata[1];
      Rudder_center   = Chdata[0];
      /////////////////////////////////////
      Phi_bias   = Phi;
      Theta_bias = Theta;
      Psi_bias   = Psi;
      /////////////////////////////////////
    }
    else
    {
      Pref = phi_pid.update(phi_err);
      Qref = theta_pid.update(theta_err);
      Rref = Psi_ref;//psi_pid.update(psi_err);//Yawは角度制御しない
    }

    //Logging
    logging();

    E_time2=time_us_32();
    D_time2=E_time2-S_time2;

  }
}

void logging(void)
{  
  //Logging
  if(Chdata[4]>(CH5MAX+CH5MIN)*0.5)
  { 
    if(Logflag==0)
    {
      Logflag=1;
      LogdataCounter=0;
    }
    if(LogdataCounter+DATANUM<LOGDATANUM)
    {
      Logdata[LogdataCounter++]=Xe(0,0);                  //1
      Logdata[LogdataCounter++]=Xe(1,0);                  //2
      Logdata[LogdataCounter++]=Xe(2,0);                  //3
      Logdata[LogdataCounter++]=Xe(3,0);                  //4
      Logdata[LogdataCounter++]=Xe(4,0);                  //5
      Logdata[LogdataCounter++]=Xe(5,0);                  //6
      Logdata[LogdataCounter++]=Xe(6,0);                  //7
      Logdata[LogdataCounter++]=Wp;//-Pbias;              //8
      Logdata[LogdataCounter++]=Wq;//-Qbias;              //9
      Logdata[LogdataCounter++]=Wr;//-Rbias;              //10

      Logdata[LogdataCounter++]=Ax;                       //11
      Logdata[LogdataCounter++]=Ay;                       //12
      Logdata[LogdataCounter++]=Az;                       //13
      Logdata[LogdataCounter++]=Mx;                       //14
      Logdata[LogdataCounter++]=My;                       //15
      Logdata[LogdataCounter++]=Mz;                       //16
      Logdata[LogdataCounter++]=Pref;                     //17
      Logdata[LogdataCounter++]=Qref;                     //18
      Logdata[LogdataCounter++]=Rref;                     //19
      Logdata[LogdataCounter++]=Phi-Phi_bias;             //20

      Logdata[LogdataCounter++]=Theta-Theta_bias;         //21
      Logdata[LogdataCounter++]=Psi-Psi_bias;             //22
      Logdata[LogdataCounter++]=Phi_ref;                  //23
      Logdata[LogdataCounter++]=Theta_ref;                //24
      Logdata[LogdataCounter++]=Psi_ref;                  //25
      Logdata[LogdataCounter++]=P_com;                    //26
      Logdata[LogdataCounter++]=Q_com;                    //27
      Logdata[LogdataCounter++]=R_com;                    //28
      Logdata[LogdataCounter++]=p_pid.m_integral;//m_filter_output;    //29
      Logdata[LogdataCounter++]=q_pid.m_integral;//m_filter_output;    //30

      Logdata[LogdataCounter++]=r_pid.m_integral;//m_filter_output;    //31
      Logdata[LogdataCounter++]=phi_pid.m_integral;//m_filter_output;  //32
      Logdata[LogdataCounter++]=theta_pid.m_integral;//m_filter_output;//33
      Logdata[LogdataCounter++]=Pbias;                    //34
      Logdata[LogdataCounter++]=Qbias;                    //35

      Logdata[LogdataCounter++]=Rbias;                    //36
      Logdata[LogdataCounter++]=T_ref;                    //37
      Logdata[LogdataCounter++]=Acc_norm;                 //38
      Logdata[LogdataCounter++] = (float)g_z_log;

   
    }
    else Logflag=2;
  }
  else
  { 
    if(Logflag>0)
    {
      Logflag=0;
      LogdataCounter=0;
    }
  }
}

void log_output(void)
{
  if(LogdataCounter==0)
  {
    printPQR();
    printf("#Roll rate PID gain\n");
    p_pid.printGain();
    printf("#Pitch rate PID gain\n");
    q_pid.printGain();
    printf("#Yaw rate PID gain\n");
    r_pid.printGain();
    printf("#Roll angle PID gain\n");
    phi_pid.printGain();
    printf("#Pitch angle PID gain\n");
    theta_pid.printGain();
  }
  if(LogdataCounter+DATANUM<LOGDATANUM)
  {
    //LockMode=0;
    printf("%10.2f ", Log_time);
    Log_time=Log_time + 0.01;
    for (uint8_t i=0;i<DATANUM;i++)
    {
      printf("%12.5f",Logdata[LogdataCounter+i]);
    }
    printf("\n");
    LogdataCounter=LogdataCounter + DATANUM;
  }
  else 
  {
    Arm_flag=3;
    Logoutputflag=0;
    LockMode=0;
    Log_time=0.0;
    LogdataCounter=0;
  }
}


void gyroCalibration(void)
{
  float wp,wq,wr;
  float sump,sumq,sumr;
  uint16_t N=400;
  for(uint16_t i=0;i<N;i++)
  {
    sensor_read();
    sump=sump+Wp;
    sumq=sumq+Wq;
    sumr=sumr+Wr;
  }
  Pbias=sump/N;
  Qbias=sumq/N;
  Rbias=sumr/N;
}

void sensor_read(void)
{
  float mx1, my1, mz1, mag_norm, acc_norm, rate_norm;

  imu_mag_data_read();
  Ax =-acceleration_mg[0]*GRAV*0.001;
  Ay =-acceleration_mg[1]*GRAV*0.001;
  Az = acceleration_mg[2]*GRAV*0.001;
  Wp = angular_rate_mdps[0]*M_PI*5.55555555e-6;//5.5.....e-6=1/180/1000
  Wq = angular_rate_mdps[1]*M_PI*5.55555555e-6;
  Wr =-angular_rate_mdps[2]*M_PI*5.55555555e-6;
  Mx0 =-magnetic_field_mgauss[0];
  My0 = magnetic_field_mgauss[1];
  Mz0 =-magnetic_field_mgauss[2];

  
  acc_norm = sqrt(Ax*Ax + Ay*Ay + Az*Az);
  if (acc_norm>250.0) OverG_flag = 1;
  Acc_norm = acc_filter.update(acc_norm);
  rate_norm = sqrt(Wp*Wp + Wq*Wq + Wr*Wr);
  if (rate_norm > 6.0) OverG_flag =1;

/*地磁気校正データ
回転行列
[[ 0.65330968  0.75327755 -0.07589064]
 [-0.75666134  0.65302622 -0.03194321]
 [ 0.02549647  0.07829232  0.99660436]]
中心座標
122.37559195017053 149.0184454603531 -138.99116060635413
W
-2.432054387460946
拡大係数
0.003077277151877191 0.0031893151610213463 0.0033832794976645804

//回転行列
const float rot[9]={0.65330968, 0.75327755, -0.07589064,
                   -0.75666134, 0.65302622, -0.03194321,
                    0.02549647, 0.07829232,  0.99660436};
//中心座標
const float center[3]={122.37559195017053, 149.0184454603531, -138.99116060635413};
//拡大係数
const float zoom[3]={0.003077277151877191, 0.0031893151610213463, 0.0033832794976645804};
*/
  //回転行列
  const float rot[9]={-0.78435472, -0.62015392, -0.01402787,
                       0.61753358, -0.78277935,  0.07686857,
                      -0.05865107,  0.05162955,  0.99694255};
  //中心座標
  const float center[3]={-109.32529343620176, 72.76584808916506, 759.2285249891385};
  //拡大係数
  const float zoom[3]={0.002034773458122364, 0.002173892202021849, 0.0021819494099235273};

//回転・平行移動・拡大
  mx1 = zoom[0]*( rot[0]*Mx0 +rot[1]*My0 +rot[2]*Mz0 -center[0]);
  my1 = zoom[1]*( rot[3]*Mx0 +rot[4]*My0 +rot[5]*Mz0 -center[1]);
  mz1 = zoom[2]*( rot[6]*Mx0 +rot[7]*My0 +rot[8]*Mz0 -center[2]);
//逆回転
  Mx = rot[0]*mx1 +rot[3]*my1 +rot[6]*mz1;
  My = rot[1]*mx1 +rot[4]*my1 +rot[7]*mz1;
  Mz = rot[2]*mx1 +rot[5]*my1 +rot[8]*mz1; 

  mag_norm=sqrt(Mx*Mx +My*My +Mz*Mz);
  Mx/=mag_norm;
  My/=mag_norm;
  Mz/=mag_norm;
}

void variable_init(void)
{
  //Variable Initalize
  Xe << 1.00, 0.0, 0.0, 0.0,0.0,0.0, 0.0;
  Xp =Xe;

  Q <<  6.0e-5, 0.0    , 0.0    ,  0.0    , 0.0    , 0.0   ,
        0.0   , 5.0e-5 , 0.0    ,  0.0    , 0.0    , 0.0   ,
        0.0   , 0.0    , 2.8e-5 ,  0.0    , 0.0    , 0.0   ,
        0.0   , 0.0    , 0.0    ,  5.0e-5 , 0.0    , 0.0   ,
        0.0   , 0.0    , 0.0    ,  0.0    , 5.0e-5 , 0.0   ,
        0.0   , 0.0    , 0.0    ,  0.0    , 0.0    , 5.0e-5;

  R <<  1.701e0, 0.0     , 0.0     , 0.0   , 0.0   , 0.0   ,
        0.0     , 2.799e0, 0.0     , 0.0   , 0.0   , 0.0   ,
        0.0     , 0.0     , 1.056e0, 0.0   , 0.0   , 0.0   ,
        0.0     , 0.0     , 0.0     , 2.3e-1, 0.0   , 0.0   ,
        0.0     , 0.0     , 0.0     , 0.0   , 1.4e-1, 0.0   ,
        0.0     , 0.0     , 0.0     , 0.0   , 0.0   , 0.49e-1;
          
  G <<   1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 
        -1.0, 1.0,-1.0, 0.0, 0.0, 0.0, 
        -1.0,-1.0, 1.0, 0.0, 0.0, 0.0, 
         1.0,-1.0,-1.0, 0.0, 0.0, 0.0, 
         0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 
         0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 
         0.0, 0.0, 0.0, 0.0, 0.0, 1.0;
  
  G=G*0.01;

  Beta << 0.0, 0.0, 0.0;
  
  P <<  1e0,  0,   0,   0,   0,  0,   0,  
        0  ,1e0,   0,   0,   0,  0,   0,
        0  ,  0, 1e0,   0,   0,  0,   0,  
        0  ,  0,   0, 1e0,   0,  0,   0, 
        0  ,  0,   0, 0  , 1e0,  0,   0,  
        0  ,  0,   0, 0  ,   0,1e0,   0,  
        0  ,  0,   0, 0  ,   0,  0, 1e0;
}

void printPQR(void)
{
  volatile int m=0;
  volatile int n=0;
  //Print P
  printf("#P\n");
  for (m=0;m<7;m++)
  {
    printf("# ");
    for (n=0;n<7;n++)
    {
      printf("%12.4e ",P(m,n));
    }
    printf("\n");
  }
  //Print Q
  printf("#Q\n");
  for (m=0;m<6;m++)
  {
    printf("# ");
    for (n=0;n<6;n++)
    {
      printf("%12.4e ",Q(m,n));
    }
    printf("\n");
  }
  //Print R
  printf("#R\n");
  for (m=0;m<6;m++)
  {
    printf("# ");
    for (n=0;n<6;n++)
    {
      printf("%12.4e ",R(m,n));
    }
    printf("\n");
  }
}

void output_data(void)
{
  printf("%9.3f,"
         "%13.8f,%13.8f,%13.8f,%13.8f,"
         "%13.8f,%13.8f,%13.8f,"
         "%6lu,%6lu,"
         "%13.8f,%13.8f,%13.8f,"
         "%13.8f,%13.8f,%13.8f,"
         "%13.8f,%13.8f,%13.8f"
         //"%13.8f"
         "\n"
            ,Elapsed_time//1
            ,Xe(0,0), Xe(1,0), Xe(2,0), Xe(3,0)//2~5 
            ,Xe(4,0), Xe(5,0), Xe(6,0)//6~8
            //,Phi-Phi_bias, Theta-Theta_bias, Psi-Psi_bias//6~8
            ,D_time, D_time2//10,11
            ,Ax, Ay, Az//11~13
            ,Wp, Wq, Wr//14~16
            ,Mx, My, Mz//17~19
            //,mag_norm
        ); //20
}
void output_sensor_raw_data(void)
{
  printf("%9.3f,"
         "%13.5f,%13.5f,%13.5f,"
         "%13.5f,%13.5f,%13.5f,"
         "%13.5f,%13.5f,%13.5f"
         "\n"
            ,Elapsed_time//1
            ,Ax, Ay, Az//2~4
            ,Wp, Wq, Wr//5~7
            ,Mx, My, Mz//8~10
        ); //20
}

void kalman_filter(void)
{
  //Kalman Filter
  float dt=0.01;
  Omega_m << Wp, Wq, Wr;
  Z << Ax, Ay, Az, Mx, My, Mz;
  ekf(Xp, Xe, P, Z, Omega_m, Q, R, G*dt, Beta, dt);
}


PID::PID()
{
  m_kp=1.0e-8;
  m_ti=1.0e8;
  m_td=0.0;
  m_integral=0.0;
  m_filter_time_constant=0.01;
  m_filter_output=0.0;
  m_err=0.0;
  m_h=0.01;
}

void PID::set_parameter(
    float kp, 
    float ti, 
    float td,
    float filter_time_constant, 
    float h)
{
  m_kp=kp;
  m_ti=ti;
  m_td=td;
  m_filter_time_constant=filter_time_constant;
  m_h=h;
}

void PID::reset(void)
{
  m_integral=0.0;
  m_filter_output=0.0;
  m_err=0.0;
  m_err2=0.0;
  m_err3=0.0;
}

void PID::i_reset(void)
{
  m_integral=0.0;
}
void PID::printGain(void)
{
  printf("#Kp:%8.4f Ti:%8.4f Td:%8.4f Filter T:%8.4f h:%8.4f\n",m_kp,m_ti,m_td,m_filter_time_constant,m_h);
}

float PID::filter(float x)
{
  m_filter_output = m_filter_output * m_filter_time_constant/(m_filter_time_constant + m_h) 
                  + x * m_h/(m_filter_time_constant + m_h);   
  return m_filter_output;
}

float PID::update(float err)
{
  float d;
  m_integral = m_integral + m_h * err;
  if(m_integral> 30000.0)m_integral = 30000.0;
  if(m_integral<-30000.0)m_integral =-30000.0;
  m_filter_output = filter((err-m_err3)/m_h);
  m_err3 = m_err2;
  m_err2 = m_err;
  m_err  = err;
  return m_kp*(err + m_integral/m_ti + m_td * m_filter_output); 
}

Filter::Filter()
{
  m_state = 0.0;
  m_T = 0.0025;
  m_h = 0.0025;
}

void Filter::reset(void)
{
  m_state = 0.0;
}

void Filter::set_parameter(float T, float h)
{
  m_T = T;
  m_h = h;
}

float Filter::update(float u)
{
  m_state = m_state * m_T /(m_T + m_h) + u * m_h/(m_T + m_h);
  m_out = m_state;
  return m_out;
}