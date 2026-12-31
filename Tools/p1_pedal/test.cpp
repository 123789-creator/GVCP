#include "../../libraries/AP_HAL/examples/P1Pedal/Pedal.h"
#include <cassert>
#include <cstdio>

int main()
{
    Pedal p;
    for (int dir = -1; dir <= 1; dir += 2) {
        p.reset();
        for (int i=0; i<500; ++i) { assert(p.update(4170,dir,10,true,true)==0); }
        for (int i=0; i<29; ++i) { assert(p.update(830,dir,10,true,true)==0); }
        assert(p.direction==0);
        assert(p.update(830,dir,10,true,true)==0);
        assert(p.direction==dir);
        for (int i=0; i<700; ++i) { p.update(4170,dir,10,true,false); }
        assert(p.update(4170,dir,10,true,false)==dir*5000);
        p.update(2535,dir,10,true,false);
        assert(p.update(2535,dir,10,true,false)==dir*2500);
        assert(p.update(830,dir,10,true,false)==0);
        for (int i=0; i<14; ++i) { assert(p.update(4170,dir,10,true,false)==0); }
        assert(p.update(4170,dir,10,true,false)==dir*105);
        assert(p.update(4170,-dir,10,true,false)==0);
        assert(p.update(4170,-dir,10,true,true)==0);
        assert(p.direction==0);
    }
    for (int fault=0; fault<6; ++fault) {
        p.reset();
        for (int i=0; i<40; ++i) { assert(p.update(830,0,10,true,true)==0); }
        assert(p.update(830,1,10,true,true)==0);
        for (int i=0; i<50; ++i) { p.update(3000,1,10,true,false); }
        assert(p.update(3000,1,10,true,false)>0);
        assert(p.update(fault==0?649:(fault==1?4300:3000),
                        fault==2?2:(fault==3?0:1),fault==4?51:10,fault!=5,false)==0);
        assert(p.update(3000,1,10,true,true)==0);
    }
    uint8_t d[8];
    for (int rpm=-5000; rpm<=5000; ++rpm) {
        pack_k2(rpm,123,d);
        assert((d[2]+256*d[3])==32000+rpm);
        assert(d[0]==0 && d[1]==125 && d[4]==(rpm==0?0:3) && !d[5] && !d[6] && d[7]==123);
    }
    puts("PASS");
}