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
    if(test>=21) v._auto_arm.v=2;
    if(test==25 || test==26) v._sync.v=1;
    bus.permit_trim=v._sync.v==1;
    v.init();
    for(tick=10;tick<=36000;tick+=10) {
        const bool drive=test==19 || test==20 || test==25 || test==26;
        const int dir=(test==20 || test==26)?-1:1;
        if(drive && tick>=4000){
            pins.f=dir==1;
            pins.r=dir==-1;
            if(tick>=4500 && tick<8000)analog.v=std::min(2.7f,.9f+(tick-4500)*.001f);
            else analog.v=.83f;
        }
        const bool window=tick>=1300 && tick<1600;
        if(test==21) pins.f=tick<3000;
        if(test==22) analog.v=tick<3000?1.2f:.83f;
        if(test==23) pins.f=true;
        if(test==24) pins.r=window;
        if(test==27) v._spd_max.v=0;
        if(test==28) pins.r=pins.f=true;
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
            const bool trim=bus.permit_trim && tick>=7700 && tick<8000;
            const int raw=trim ? 32000+dir*((i==(test==25?0:1))?2050:1910) : 32000+(test==17 && window?20:bus.last_rpm);
            const uint8_t a[]={61,1,0,125,0,125,uint8_t(raw),uint8_t(raw>>8)};
            const uint8_t b[]={70,70,3,uint8_t(test==18 && window),0,0,0,1};
            bus.rx.emplace_back(0x9801d0efU+i,a,8);
            bus.rx.emplace_back(0x9802d0efU+i,b,8);
        }
        v.update(true,arm.armed);
        arm.gvcp_monitor();
        if(tick%1000==0)arm.gvcp_startup();
        if(tick==2200 && test==21)assert(gcs().values.at("GV_WHY")==2);
        if(tick==2200 && test==22)assert(gcs().values.at("GV_WHY")==5);
        if(tick==2200 && test==16)assert(gcs().values.at("GV_WHY")==10 || gcs().values.at("GV_WHY")==12);
        if(!drive || tick<4000)assert(!bus.last_rpm && !v._ready);
        if(drive){
            if(tick<4500 || tick>=8000)assert(!bus.last_rpm);
            if(tick==4400)assert(v._ready && arm.armed);
            if(tick>=7700 && tick<8000){
                assert(bus.last_rpm==dir*(test==26?2080:2100));
                assert(bus.front_cmd==dir*(test==25?2080:2100));
            }
        }
        if(tick<3000)assert(!arm.armed);
        if(tick==4000 && (test==9 || test==15))assert(arm.armed);
    }
    const bool expected=test==0 || test==13 || test==16 || test==19 || test==20 || test==21 || test==22 || test==25 || test==26;
    if(test==2)assert(gcs().values.at("GV_CANCEL")==2);
    if(test==6 || test==23)assert(gcs().values.at("GV_CANCEL")==35);
    if(test==24)assert(gcs().values.at("GV_CANCEL")==4 || gcs().values.at("GV_CANCEL")==3);
    if(test==27)assert(gcs().values.at("GV_WHY")==21);
    if(test==28)assert(gcs().values.at("GV_CANCEL")==4);
    assert(arm.armed==expected);
    assert(arm.attempts==unsigned(expected || test==8 || test==9 || test==15));
}
