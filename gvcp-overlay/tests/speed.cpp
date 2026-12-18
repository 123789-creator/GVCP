#include "AP_MX_CAN/BenchSpeed.h"
#include <cassert>
#include <cmath>
#include <climits>

int main()
{
    // 仅为离线模拟数据，绝不作为实际台架参数。
    BenchSpeed v;
    BenchSpeed::Limits test{150,200,5,20,40};
    uint32_t now = UINT32_MAX-260;
    auto step = [&](int32_t cmd, bool permit=true, bool ok=true, float rpm=0,
                    float iq=0, float voltage=32) {
        now += 50;
        v.input(cmd,now);
        return v.step(now,test,permit,ok,rpm,iq,voltage);
    };
    auto prepare = [&](){
        v.reset();
        for (int i=0;i<11;i++) assert(step(0)==0);
        assert(v.state()==BenchSpeed::State::Ready);
    };
    assert(!step(100));
    prepare();
    assert(step(100)==100);
    assert(!step(-100));
    for (int i=0;i<24;i++) assert(!step(-100));
    prepare();
    for (int i=0;i<20;i++) assert(step(-100)==-100);
    assert(!step(-100));
    prepare();assert(!step(99));
    prepare();assert(!step(151));
    prepare();assert(!step(INT_MIN));
    prepare();assert(!step(100,false));
    prepare();assert(!step(100,true,false));
    prepare();assert(step(100)==100);assert(!step(100,true,true,-20));
    prepare();assert(step(100)==100);assert(!step(100,true,true,200));
    prepare();assert(!step(100,true,true,0,5));
    prepare();assert(!step(100,true,true,0,0,NAN));
    prepare();assert(!step(100,true,true,0,0,41));
    prepare();assert(step(100)==100);
    for (int i=0;i<2;i++) assert(v.step(now+=50,test,true,true,0,0,32)==100);
    assert(!v.step(now+=50,test,true,true,0,0,32));
    assert(!step(100));
    prepare(); now+=101; assert(!step(100));
    test={};
    for (int i=0;i<20;i++) assert(!step(0));
    assert(!step(100));
}
