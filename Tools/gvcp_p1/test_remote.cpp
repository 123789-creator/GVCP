#include "Rover/GreenRemote.h"
#include <cassert>
#include <cstdio>
struct Receiver {
    uint16_t data[16]={1500,1500,1500,1500,1500,1000,1000,2000};
    int quality=80, count=8;
    bool updated=true;
    const char *name="CRSF";
    bool new_input(){return updated;}
    int num_channels(){return count;}
    int get_rx_link_quality(){return quality;}
    const char *protocol(){return name;}
    int read(uint16_t *out,int n){memcpy(out,data,n*sizeof(uint16_t));return n;}
};
int main(){
    Receiver rx;
    GreenRemote r;
    uint32_t now=0;
    GreenInput input;
    auto step=[&](bool manual,bool failsafe){
        now+=10;
        input.hardware(rx,now,failsafe);
        r.update(input,now,manual);
    };
    auto tick=[&](){step(true,false);};
    auto enable=[&](){
        rx=Receiver{};tick();assert(r.rc.rc_valid&&!r.permit);
        rx.data[6]=2000;tick();assert(r.permit&&!r.ramp);
    };
    rx.data[6]=2000;rx.data[2]=2000;tick();assert(!r.permit);
    enable();rx.data[2]=1540;tick();assert(!r.demand);
    rx.data[2]=2000;tick();assert(r.demand==100 && r.ramp==1);
    rx.data[2]=1500;tick();assert(!r.demand && !r.ramp);
    assert(!r.active()&&!r.permit&&r.reason==7);
    rx.data[2]=2000;tick();assert(!r.permit&&!r.demand);
    enable();rx.data[2]=2000;tick();assert(r.active());
    rx.data[2]=1000;tick();assert(!r.permit&&r.reason==9);
    rx=Receiver{};tick();rx.data[6]=1500;tick();assert(!r.permit);
    rx.data[6]=2000;tick();assert(r.permit);
    rx.data[2]=1459;tick();assert(r.active() && r.demand==-1);
    rx.data[2]=1460;tick();assert(!r.permit && !r.ramp);
    rx.data[2]=1459;tick();assert(!r.active());
    enable();rx.data[2]=1541;tick();assert(r.active() && r.demand==1);
    rx.data[2]=1540;tick();assert(!r.permit && !r.ramp);
    enable();rx.data[2]=1000;tick();assert(r.demand==-100&&r.ramp==-1);
    rx.data[5]=1500;tick();assert(!r.permit&&!r.demand&&r.reason==6);
    rx.data[5]=1000;tick();assert(!r.permit);
    enable();rx.data[7]=1000;tick();tick();assert(r.resets==1&&!r.permit&&r.reason==8);
    enable();rx.updated=false;for(int n=0;n<15;n++){tick();}assert(!r.rc.rc_valid&&!r.permit);
    rx.updated=true;tick();assert(!r.permit);
    enable();rx.quality=0;tick();assert(!r.rc.rc_valid);
    enable();rx.name="SBUS";tick();assert(!r.rc.rc_valid);
    enable();rx.count=7;tick();assert(!r.rc.rc_valid);
    enable();rx.data[2]=899;tick();assert(!r.rc.rc_valid);
    enable();step(true,true);assert(!r.rc.rc_valid);
    enable();step(false,false);assert(!r.permit);
    enable();now+=50;tick();assert(!r.permit);
    // Replay identical channel snapshots via both adapters across timer wrap.
    GreenRemote a,b;
    GreenInput hw,mp;
    rx=Receiver{};
    rx.count=16;
    rx.data[15]=1777;
    now=0xfffffff0U;
    auto both=[&](int c3,int c6,int c7,int c8){
        now+=10;
        rx.data[2]=c3; rx.data[5]=c6; rx.data[6]=c7; rx.data[7]=c8;
        hw.hardware(rx,now,false);
        mp.mavlink(now,rx.data);
        a.update(hw,now,true);
        b.update(mp,now,true);
        assert(a.rc.rc_valid==b.rc.rc_valid && a.reason==b.reason);
        assert(!memcmp(a.rc.rc_ch,b.rc.rc_ch,sizeof(a.rc.rc_ch)));
        assert(a.permit==b.permit && a.revoked==b.revoked && a.reset_request==b.reset_request);
        assert(a.demand==b.demand && a.ramp==b.ramp && a.throttle==b.throttle);
        assert(a.frames==b.frames && a.resets==b.resets);
        if (a.rc.rc_valid) {
            assert(a.rc.rc_source==GreenRC::Source::HW_CRSF && a.rc.rc_lq==80);
            assert(b.rc.rc_source==GreenRC::Source::SIM_MAVLINK && b.rc.rc_lq==-1);
            assert(a.rc.rc_ch[15]==1777);
        }
    };
    both(1500,1000,1000,1000); assert(!a.reset_request);
    for(int x=899;x<=2101;x++) {
        both(1500,1000,1000,2000);
        both(1500,1000,2000,2000);
        both(x,1000,2000,2000);
        if(x<900 || x>2100) { assert(!a.rc.rc_valid && a.reason==4); }
        else if(x>=1460 && x<=1540) { assert(!a.throttle && !a.active()); }
        else { assert(a.active() && (a.throttle>0)==(x>1500)); }
        both(1500,1000,2000,2000);
        both(1500,2000,2000,1000);
        assert(a.revoked && !a.permit && !a.reset_request && a.reason==6);
        both(1500,1000,2000,2000); assert(a.revoked && !a.permit);
    }
    both(1500,1000,1000,2000);
    both(1500,1000,2000,2000);
    both(1800,1000,2000,1000); assert(!a.permit && !a.reset_request);
    both(1500,1000,2000,1000); assert(!a.reset_request);
    both(1500,1000,2000,2000);
    both(1500,1000,2000,1000); assert(a.reset_request && a.resets==1);
    both(1500,1000,2000,1000); assert(!a.reset_request && a.resets==1);
    both(1500,1000,2000,2000); assert(!a.permit);
    both(1500,1000,1000,2000);
    both(1500,1000,2000,2000); assert(a.permit);
    for(int i=0;i<15;i++){
        now+=10; a.update(hw,now,true); b.update(mp,now,true);
        assert(a.rc.rc_valid==(i<14) && a.rc.rc_valid==b.rc.rc_valid);
    }
    assert(a.reason==2 && b.reason==2 && !a.permit && !b.permit);
    assert(a.rc.rc_source==GreenRC::Source::NONE && !a.rc.rc_ch[15]);
    rx.data[7]=1000; mp.mavlink(now,rx.data);
    rx.data[5]=2000; mp.mavlink(now,rx.data);
    rx.data[5]=1000; rx.data[7]=2000; mp.mavlink(now,rx.data);
    b.update(mp,now,true); assert(b.revoked && b.reason==6 && !b.reset_request);
    for(int i=0;i<5;i++){mp.mavlink(now,rx.data);}
    b.update(mp,now,true); assert(!b.rc.rc_valid && b.reason==4);
    puts("PASS unified RC16 adapter equivalence, CH6 burst, CH8 edge, stale, wrap");
    puts("PASS native CRSF preview: channels, center, direction, revoke, reset, stale, failsafe");
}
