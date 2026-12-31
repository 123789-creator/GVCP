#include "p1.cpp"
#include <cstdlib>
int main(int argc, char **argv) {
    using namespace AP_HAL;
    assert(argc==2);
    const int test=atoi(argv[1]);
    AP_Arming_Rover arm;
    GVCP &v=rover.g2.gvcp;
    v._enable.v=2; v._thr_min.v=.9f; v._thr_max.v=4.5f;
    v._iq_max.v=400; v._spd_max.v=4200; v._spd_acc.v=750;
    v._auto_arm.v=test==1?0:1;
    pins.f=pins.r=false;analog.v=.83f;
    v.init();
    for(tick=10;tick<=36000;tick+=10) {
        const bool drive=test==19 || test==20;
        const int dir=test==20?-1:1;
        if(drive && tick>=4000){
            pins.f=dir==1;
            pins.r=dir==-1;
            if(tick>=4500 && tick<8000)analog.v=std::min(2.7f,.9f+(tick-4500)*.001f);
            else analog.v=.83f;
        }
        const bool window=tick>=1300 && tick<1600;
        if(test==2) pins.f=tick<300;
        if(test==3) analog.v=window?1.1f:.83f;
        if(test==4) SRV_Channels::estop=window;
        if(test==5) rover.failsafe.bits=window;
        if(test==6) AP_Notify::flags.pre_arm_check=tick>31000;
        if(test==7 && window) arm.gvcp_cancel_restart();
        if(test==8) arm.permit=tick>4000;
        if(test==9 && tick==4100) arm.disarm(AP_Arming_Rover::Method::MAVLINK,true);
        if(test==10 && window) v._auto_arm.v=0;
        if(test==11 && window) v._spd_max.v=300;
        if(test==12) pins.r=window;
        if(test==13) AP_Notify::flags.pre_arm_check=tick>=12000;
        for(int i=0;i<2;++i){
            if(i && ((test==14 && window) || (test==15 && tick>=4100 && tick<4600) ||
                     (test==16 && tick<5000)))continue;
            const int raw=32000+(test==17 && window?20:bus.last_rpm);
            const uint8_t a[]={61,1,0,125,0,125,uint8_t(raw),uint8_t(raw>>8)};
            const uint8_t b[]={70,70,3,uint8_t(test==18 && window),0,0,0,1};
            bus.rx.emplace_back(0x9801d0efU+i,a,8);
            bus.rx.emplace_back(0x9802d0efU+i,b,8);
        }
        v.update(true,arm.armed);
        arm.gvcp_monitor();
        if(tick%1000==0)arm.gvcp_startup();
        if(!drive || tick<4000)assert(!bus.last_rpm && !v._ready);
        if(drive){
            if(tick<4500 || tick>=8000)assert(!bus.last_rpm);
            if(tick==4400)assert(v._ready && arm.armed);
            if(tick>=7700 && tick<8000)assert(bus.last_rpm==dir*2100);
        }
        if(tick<3000)assert(!arm.armed);
        if(tick==4000 && (test==9 || test==15))assert(arm.armed);
    }
    const bool expected=test==0 || test==13 || test==16 || test==19 || test==20;
    assert(arm.armed==expected);
    assert(arm.attempts==unsigned(expected || test==8 || test==9 || test==15));
}
