#pragma once
#include <algorithm>
#include <cmath>

struct AltCascadeParams{
  // 外側: 高さPI → v_ref[m/s]
  float kh_p=1.5f, kh_i=0.6f;
  float vref_rate=0.8f;  // [m/s] / s
  float vref_abs=1.2f;   // [m/s] 上限

  // 内側: 速度PID → du（duty）
  float kv_p=0.35f, kv_i=0.10f, kv_d=0.05f;
  float du_abs=0.05f;    // ±5% duty
};

class AltCascade{
public:
  void reset(){ ih_=iv_=evp_=vref_=0; }
  void set_params(const AltCascadeParams&p){ prm_=p; }

  float update(float href,float h,float v,float dt){
    // 外側 PI → vref
    const float eh=href-h; ih_+=eh*dt;
    float vref=prm_.kh_p*eh + prm_.kh_i*ih_;
    float dv=vref-vref_; const float dvmax=prm_.vref_rate*dt;
    if(dv>dvmax) dv=dvmax; else if(dv<-dvmax) dv=-dvmax;
    vref_+=dv;
    if(vref_> prm_.vref_abs) vref_= prm_.vref_abs;
    if(vref_<-prm_.vref_abs) vref_=-prm_.vref_abs;

    // 内側 PID → du
    const float ev=vref_-v; iv_+=ev*dt;
    const float dev=(dt>1e-6f)? (ev-evp_)/dt : 0; evp_=ev;

    float du=prm_.kv_p*ev + prm_.kv_i*iv_ + prm_.kv_d*dev;

    // 出力クランプ（簡易AWU）
    if(du> prm_.du_abs) du= prm_.du_abs;
    if(du<-prm_.du_abs) du=-prm_.du_abs;
    return du;
  }

  float vref()const{ return vref_; }

private:
  AltCascadeParams prm_{};
  float ih_{0}, iv_{0}, evp_{0}, vref_{0};
};
