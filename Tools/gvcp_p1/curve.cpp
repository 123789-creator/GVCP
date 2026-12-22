#include <cassert>
#include <cstdio>
#include "Rover/PedalStart.h"
int main() {
    using P=PedalStart::Phase;
    PedalStart gate;
    uint32_t now=UINT32_MAX-160;
    auto sample=[&](float pedal,int16_t goal,uint32_t ms,bool moving=false){
        now+=ms;
        return gate.step(now,ms,pedal,goal,5,!moving,moving);
    };
    for(int i=0;i<80;i++)assert(sample(.05f,5,10)==0 && !gate.ready());
    now=UINT32_MAX-160;
    for(int i=0;i<30;i++)assert(sample(.049f,0,10)==0 && !gate.ready());
    assert(sample(.049f,0,10)==0 && gate.ready());
    assert(sample(1,100,10)==0 && gate.phase==P::ZERO_HOLD);
    assert(sample(0,0,10)==0 && !gate.ready());
    for(int i=0;i<120;i++)assert(sample(1,100,10)==0 && !gate.ready());
    for(int i=0;i<31;i++)assert(sample(0,0,10)==0);
    for(int i=0;i<31;i++)assert(sample(1,100,10)==0);
    assert(sample(1,100,50)==0);
    assert(sample(1,100,50)==1);
    assert(sample(1,100,50,true)==1);
    assert(sample(1,100,50,true)==2);
    assert(sample(0,0,10,true)==0 && !gate.ready());
    for(int i=0;i<50;i++)assert(sample(0,0,10,true)==0 && !gate.ready());
    puts("PASS rollover, strict 5 percent, interrupted hold, timestep clamp, coasting");
}
