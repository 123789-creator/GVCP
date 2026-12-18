#include "Rover/BenchPermit.h"
#include <cassert>
int main() {
    using B=BenchPermit;
    B::Sample s{true,false,true,true,0,0,32,7.5f,1234};
    assert(B::evaluate({},s)==(B::Emergency|B::Limits|B::Board));
    B::Hardware h{true,true,8,1300,24,36,true}; // synthetic only
    assert(!B::evaluate(h,s));
    auto x=s;
    x.online=false; assert(B::evaluate(h,x)&B::Link);
    x=s; x.fault=true; assert(B::evaluate(h,x)&B::Fault);
    x=s; x.k2_a=400; assert(B::evaluate(h,x)&B::Current);
    x=s; x.iq=-8; assert(B::evaluate(h,x)&B::Current);
    x=s; x.k2_rpm=1500; assert(B::evaluate(h,x)&B::Speed);
    x=s; x.rpm=-11; assert(B::evaluate(h,x)&B::Motion);
    x=s; x.volts=NAN; assert(B::evaluate(h,x)&B::Voltage);
    x=s; x.config_ok=false; assert(B::evaluate(h,x)&B::Config);
    x=s; x.stop_tx=false; assert(B::evaluate(h,x)&B::StopTx);
    h.emergency_released=false; assert(B::evaluate(h,s)&B::Emergency);
    h.emergency_released=true; h.feedback_valid=false;
    assert(B::evaluate(h,s)&B::Emergency);
    h.feedback_valid=true; h.allowed_a=INFINITY; assert(B::evaluate(h,s)&B::Limits);
}
