#pragma once
#include <cmath>
#include <cstdint>

struct AltEKFParams { float q_acc=3.0f; float r_h=0.01f; float nis_thr=6.0f; };

class AltEKF{
public:
  void reset(float h0){h_=h0; v_=0; P00_=0.10f; P01_=0; P11_=1.0f; nis_=0;}
  void set_params(const AltEKFParams&p){prm_=p;}

  // dt[s], a_up[m/s^2]（世界座標“上向き”の実加速度 = 重力除去後）, meas: ToF高さ[m]
  void step(float dt,float a_up,bool meas,float h_meas){
    const float dt2=dt*dt;
    const float h_pred=h_+v_*dt+0.5f*dt2*a_up;
    const float v_pred=v_+a_up*dt;

    const float q=prm_.q_acc;
    const float Q00=0.25f*dt2*dt2*q, Q01=0.5f*dt2*dt*q, Q11=dt2*q;

    const float FP00=P00_+P01_*dt, FP01=P01_+P11_*dt;
    float P00=FP00+(FP01)*dt+Q00;
    float P01=P01_+P11_*dt+Q01;
    float P11=P11_+Q11;

    float h=h_pred,v=v_pred,P00n=P00,P01n=P01,P11n=P11;

    if(meas){
      const float y=h_meas-h_pred; const float S=P00+prm_.r_h; nis_=(S>1e-6f)?(y*y/S):0;
      if(nis_<=prm_.nis_thr){
        const float K0=P00/S, K1=P01/S; h=h_pred+K0*y; v=v_pred+K1*y;
        P00n=(1-K0)*P00; P01n=(1-K0)*P01; P11n=P11-K1*P01;
      }
    }
    h_=h; v_=v; P00_=P00n; P01_=P01n; P11_=P11n;
  }

  float h()const{return h_;}   // [m]
  float v()const{return v_;}   // [m/s]
  float nis()const{return nis_;}

private:
  AltEKFParams prm_{}; float h_{0},v_{0};
  float P00_{0.1f},P01_{0},P11_{1.0f};
  float nis_{0};
};
