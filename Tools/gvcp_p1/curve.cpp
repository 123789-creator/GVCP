#include "p1.cpp"
int main() {
    using namespace AP_HAL;
    AP_Arming_Rover arm;
    auto &v=rover.g2.gvcp;
    v._enable.v=2; v._thr_min.v=.9f; v._thr_max.v=4.2f;
    v._iq_max.v=400; v._rpm_max.v=5000; v._spd_acc.v=750;
    v.init();
    auto step=[&](int rpm=0,int rear=0,int mask=3,int fault=0,int current=0,int dt=10){
        tick+=dt;
        for(int i=0;i<2;i++) {
            if(!(mask&(1<<i)))continue;
            const int raw=32000+(i?rear:rpm),iq=32000+current;
            const uint8_t one[]={61,1,0,125,uint8_t(iq),uint8_t(iq>>8),uint8_t(raw),uint8_t(raw>>8)};
            const uint8_t two[]={70,70,3,uint8_t(fault),0,0,0,uint8_t(tick/50)};
            bus.rx.emplace_back(0x9801d0efU+i,one,8);
            bus.rx.emplace_back(0x9802d0efU+i,two,8);
        }
        v.update(true,arm.armed);
        arm.gvcp_monitor();
        arm.gvcp_startup();
        return bus.last_rpm;
    };
    auto idle=[&](){for(int i=0;i<45;i++) assert(!step());};
    pins.f=false; pins.r=false; analog.v=.83f;
    idle(); assert(!v.can_arm() && !arm.armed);
    v._spd_max.v=5000; idle(); assert(!v.can_arm());
    v._spd_max.v=4500;
    for(float x:{0.f,NAN,4.3f,.91f}) {analog.v=x;idle();assert(!v.can_arm());}
    pins.f=true;analog.v=.83f;idle();assert(!v.can_arm());
    auto start=[&](bool rev=false){
        pins.f=pins.r=false;analog.v=.83f;idle();
        assert(!arm.armed && v.can_arm());
        assert(arm.arm(AP_Arming_Rover::Method::MAVLINK,true));
        pins.f=!rev; pins.r=rev;idle();assert(v._ready);
    };
    auto run=[&](int sign,int target){
        int last=0;
        for(int i=0;i<650;i++){
            analog.v=std::min(.9f+3.3f*target/4500, .9f+.01f*i);
            int n=sign*step(sign*last,sign*last);
            assert(n>=last && n<=target && (last?n-last<=8:n<=108));
            last=n;
        }
        assert(last==target);
    };
    start(); run(1,2250);
    analog.v=.83f;assert(!step(2250,2250));
    run(1,4500);pins.r=true;assert(!step(4500,4500));assert(!v._ready);
    pins.f=false;idle();assert(!v._ready);
    arm.disarm(AP_Arming_Rover::Method::MAVLINK,true);
    start(true);run(-1,2250);assert(!step(100,100));assert(!arm.armed);
    puts("PASS lockout, neutral, manual arm, forward half/full, reverse, ramp, release, shift, wrong sign");
    for(int fault=0;fault<9;fault++){
        start();analog.v=1.2f;
        for(int i=0;i<25;i++)step();
        assert(bus.last_rpm>0);
        switch(fault){
        case 0:for(int i=0;i<14;i++)step(150,150,1);break;
        case 1:step(100,100,3,1);break;
        case 2:bus.fail_once=true; step(120,120);break;
        case 3:step(4800,4800);break;
        case 4:step(150,150,3,0,-4000);break;
        case 5:for(int i=0;i<205;i++)step();break;
        case 6:analog.v=4.1f;step();break;
        case 7:step(120,120,3,0,0,51);break;
        case 8:v._spd_max.v=300;step();v._spd_max.v=4500;break;
        }
        assert(!bus.last_rpm && !arm.armed && v.pedal_trip());
        idle();assert(!arm.armed);
    }
    puts("PASS lost node, fault, rear TX failure, overspeed, Iq trip, stall, pedal jump, gap, parameter change, no auto-rearm");
    for(int sign:{1,-1}){
        start(sign<0);
        run(sign,2250);
        for(int i=0;i<400;i++){
            const int front=i<200?2600:1500;
            const int rear=i<200?1500:2600;
            assert(step(sign*front,sign*rear)==sign*2250);
            assert(bus.front_cmd==sign*2250 && arm.armed && !v.pedal_trip());
        }
        analog.v=2.0f;
        for(int i=0;i<100;i++){
            assert(step(sign*2300,sign*2150)==sign*1500);
            assert(bus.front_cmd==sign*1500);
        }
        analog.v=.83f;
        assert(!step(sign*2200,sign*1600) && !bus.front_cmd);
        arm.disarm(AP_Arming_Rover::Method::MAVLINK,true);
    }
    puts("PASS +/-2250 RPM with 1100 RPM mismatch for 4s, pedal roll-off +/-1500 at higher actual speeds, release STOP");
}
