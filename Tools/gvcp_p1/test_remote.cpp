#include "Rover/GreenRemote.h"
#include <cassert>
#include <cstdio>
struct Receiver {
    uint16_t data[8]={1500,1500,1500,1500,1500,1000,1000,2000};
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
    auto tick=[&](){r.poll(rx,now+=10,true,false);};
    auto enable=[&](){
        rx=Receiver{};tick();assert(r.valid&&!r.permit);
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
    enable();rx.updated=false;for(int n=0;n<15;n++){tick();}assert(!r.valid&&!r.permit);
    rx.updated=true;tick();assert(!r.permit);
    enable();rx.quality=0;tick();assert(!r.valid);
    enable();rx.name="SBUS";tick();assert(!r.valid);
    enable();rx.count=7;tick();assert(!r.valid);
    enable();rx.data[2]=899;tick();assert(!r.valid);
    enable();r.poll(rx,now+=10,true,true);assert(!r.valid);
    enable();r.poll(rx,now+=10,false,false);assert(!r.permit);
    enable();now+=50;tick();assert(!r.permit);
    puts("PASS native CRSF preview: channels, center, direction, revoke, reset, stale, failsafe");
}
