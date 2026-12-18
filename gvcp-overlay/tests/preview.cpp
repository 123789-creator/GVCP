// Host test only. One translation unit lets the harness inspect the preview state.
#include <cstdint>
#include <cassert>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <algorithm>
using std::isfinite;
#define HAL_CANMANAGER_ENABLED 1
#define HAL_MAX_CAN_PROTOCOL_DRIVERS 2
#define HAL_GVCP_THR_PIN 2
#define HAL_GVCP_FWD_PIN 56
#define HAL_GVCP_REV_PIN 57
#define HAL_GPIO_INPUT 0
#define AP_GROUPINFO(...) 0
#define AP_GROUPEND 0
#define GCS_SEND_TEXT(...) ((void)0)
namespace AP_Param { using GroupInfo=int; void setup_object_defaults(void*,const int*){} }
template <typename T> struct Param {
    T v{};
    operator T() const { return v; }
    T get() const { return v; }
};
using AP_Int8=Param<int8_t>;
using AP_Int16=Param<int16_t>;
using AP_Float=Param<float>;
float constrain_float(float f,float lo,float hi){return std::max(lo,std::min(f,hi));}
bool is_zero(float f){return f==0;}
static uint32_t tick;
namespace AP_HAL {
uint32_t millis(){return tick;}
uint64_t micros64(){return uint64_t(tick)*1000;}
struct AnalogSource {
    float v=0.5f;
    float voltage_average(){return v;}
    AnalogSource *channel(int){return this;}
} analog;
struct GPIO {
    bool f=true,r=false;
    bool valid_pin(int){return true;}
    bool read(int p){return p==56?f:r;}
    void pinMode(int,int){}
    void write(int,int){}
} pins;
struct HAL { AnalogSource *analogin=&analog; GPIO *gpio=&pins; };
struct CANFrame {
    static constexpr uint32_t FlagEFF=0x80000000U, MaskExtID=0x1FFFFFFFU;
    uint32_t id{};
    uint8_t data[8]{}, dlc{};
    CANFrame()=default;
    CANFrame(uint32_t i,const uint8_t *d,uint8_t n):id(i),dlc(n){memcpy(data,d,n);}
    bool isExtended() const{return id&FlagEFF;}
    bool isRemoteTransmissionRequest() const{return false;}
    bool isErrorFrame() const{return false;}
    bool isCanFDFrame() const{return false;}
};
struct CANIface {
    enum CanIOFlags { AbortOnError };
    std::deque<CANFrame> rx;
    bool off=false,full=false;
    int expected_rpm=0;
    bool fail_once=false;
    unsigned queries=0;
    unsigned sent=0, polls=0;
    bool is_initialized(){return true;}
    bool is_busoff(){return off;}
    bool select(bool &rd,bool &wr,const CANFrame *p,uint64_t until){
        assert(rd && !wr && !p && until==micros64()); ++polls; return !rx.empty();
    }
    int receive(CANFrame &f,uint64_t &t,CanIOFlags&){
        if(rx.empty()) return 0;
        f=rx.front(); rx.pop_front(); t=micros64(); return 1;
    }
    int send(const CANFrame &f,uint64_t,CanIOFlags){
        if (f.id==0x800008EFU) {
            const uint8_t expected[4]={0xd0,0,93,0};
            assert(f.dlc==4 && !memcmp(f.data,expected,4));
            ++queries;
            return full?0:1;
        }
        assert(f.id==0x8C01EFD0U && f.dlc==8);
        assert(f.data[0]==0 && f.data[1]==125 && !f.data[5] && !f.data[6]);
        assert(int(f.data[2])+256*int(f.data[3])-32000==expected_rpm);
        assert(f.data[4]==(expected_rpm==0 ? 0 : 3));
        if (fail_once) {
            assert(f.data[7]==uint8_t(sent)); ++sent;
            fail_once=false; expected_rpm=0; return 0;
        }
        assert(f.data[7]==uint8_t(sent)); ++sent; return full?0:1;
    }
} bus;
}
const AP_HAL::HAL &hal=AP_HAL::HAL{};
struct AP_CANDriver {
    virtual void init(uint8_t,bool)=0;
    virtual bool add_interface(AP_HAL::CANIface*)=0;
};
namespace AP_CAN {enum class Protocol{MX_CAN};}
struct AP_CANManager {
    static AP_CANManager *get_singleton(){static AP_CANManager m;return &m;}
    bool register_driver(AP_CAN::Protocol, AP_CANDriver *d){return d->add_interface(&AP_HAL::bus);}
};
struct GCS {
    std::map<std::string,float> values;
    void send_named_float(const char *k,float v){assert(strlen(k)<=10);values[k]=v;}
};
GCS &gcs(){static GCS g;return g;}
#define private public
#include "Rover/GVCP.h"
#undef private
#include "AP_MX_CAN/AP_MX_CAN.cpp"
#include "Rover/GVCP.cpp"

int main(){
    using namespace AP_HAL;
    GVCP v;
    v._enable.v=1; v._thr_min.v=0.5f; v._thr_max.v=4.5f;
    v._iq_max.v=10; v._rpm_max.v=1000;
    v.init();
    auto step=[&](uint32_t ms,int mask=3,int node=239,int fault=0,bool manual=true){
        tick=ms;
        const uint8_t s1[8]={61,1,0,125,0,125,0,125};
        const uint8_t s2[8]={0,0,0,uint8_t(fault),0,0,0,0};
        if(mask&1) bus.rx.emplace_back(0x9801D000U+node,s1,8);
        if(mask&2) bus.rx.emplace_back(0x9802D000U+node,s2,8);
        v.update(manual);
    };
    step(0,3,240); assert(!v._can.online());
    step(40,1); assert(!v._can.online());
    step(60); step(200); step(340); assert(!v._ready);
    step(360); assert(v._ready);
    analog.v=2.5f; step(400);
    assert(gcs().values.at("GV_RPM_REQ")==500 && v._target_current==5);
    assert(gcs().values.at("GV_CAN_OK")==1);
    step(601,1); assert(!v._can.online() && !v._ready && v._target_rpm==0);
    step(650); assert(!v._ready && v._target_rpm==0);
    analog.v=0.5f; pins.f=false; pins.r=true;
    step(700); step(740); step(1040);
    analog.v=4.5f; step(1060); assert(v._target_rpm==-1000);
    step(1080,3,239,1); assert(v._can.online() && !v._can.healthy() && !v._ready);
    analog.v=0.5f; step(1100); step(1400); assert(v._ready);
    bus.full=true; step(1420); assert(!v._ready && !v._stop_queued);
    bus.full=false; bus.off=true; step(1440); assert(!v._can.online());
    bus.off=false; analog.v=5; step(1460); assert(!v._throttle_valid);
    analog.v=0.5f; step(1500); step(1800); assert(v._ready);
    step(1820,3,239,0,false); assert(!v._ready);
    for(unsigned i=1;i<=300;i++) step(1820+i*20);
    assert(bus.sent>300 && bus.polls==bus.sent+1);
    assert(bus.queries>0);
    auto page=[&](uint8_t crc,int skip){
        uint8_t buf[198]={93,0,0xc1,0xe7,0xbc,0x88};
        const uint8_t limits[]={0x44,0x9a,0x40,0,0x40,0xf0,0,0};
        memcpy(buf+62,limits,8);
        for (int i=0;i<198;i+=7) {
            if(i==skip) continue;
            uint8_t d[8]={uint8_t(i)};
            int n=std::min(7,198-i);
            memcpy(d+1,buf+i,n);
            bus.rx.emplace_back(0x800005D0U,d,n+1);
        }
        const uint8_t final[]={239,1,0,198,0x8c,crc};
        bus.rx.emplace_back(0x800007D0U,final,6);
        step(tick+20);
    };
    step(tick+3100); page(0xc8,-1); assert(!v._can.config_ok());
    step(tick+3100); page(0xc9,14); assert(!v._can.config_ok());
    step(tick+3100); page(0xc9,-1);
    assert(v._can.config_ok() && v._can.speed_limit()==1234 && v._can.command_limit()==7.5f);
    step(tick+220); assert(gcs().values.at("GV_CFG_OK")==1);
    assert(gcs().values.at("GV_BLOCK")==1120);
    GVCP restarted; assert(restarted.blocks() & BenchPermit::Link);
    struct Packet {float param1,param2,param3,param4;};
    struct Vehicle {struct G2 {GVCP &gvcp;} g2;} rover{{v}};
    constexpr int MAV_RESULT_DENIED=2;
    auto button=[&](Packet packet) {
        #include "../Rover/button.inc"
        return -1;
    };
    assert(button({2,0,10,1})==2 && !v._duration_ms);
    assert(button({1,1,10,1})==2 && !v._duration_ms);
    assert(button({1,0,NAN,1})==2 && !v._duration_ms);
    assert(button({1,0,10,1})==2);
    step(tick+220);
    assert(gcs().values.at("GV_BTN_SIM")==100 && gcs().values.at("GV_BTN_N")==1);
    step(tick+780); assert(!v._duration_ms && v._preview_rpm==0);
    button({1,0,10,1}); button({1,0,0,0}); assert(!v._duration_ms);
    button({1,0,10,1}); assert(v._duration_ms);
    step(tick+220,0); assert(v._can.command_limit()==-1 && !v._duration_ms);
    button({1,0,10,1}); assert(!v._duration_ms);
    // 生产路径和测试路径都要求先收到两个状态帧。
    const BenchSpeed::Limits fake_limits{150,200,5,20,40};
    auto jog=[&](int rpm,int expected,bool permit=true,int mask=3,int fault=0) {
        tick+=50;
        const uint8_t one[8]={61,1,0,125,0,125,0,125};
        const uint8_t two[8]={0,0,0,uint8_t(fault),0,0,0,0};
        if(mask&1) bus.rx.emplace_back(0x9801D0EFU,one,8);
        if(mask&2) bus.rx.emplace_back(0x9802D0EFU,two,8);
        v._can.update();
        v._can._jog.input(rpm,tick);
        bus.expected_rpm=expected;
        return v._can.service_jog(fake_limits,permit);
    };
    auto zero_hold=[&](){for(int i=0;i<12;i++) assert(jog(0,0));};
    zero_hold();
#if defined(GVCP_FAKE_CAN_TEST) && !defined(CONFIG_HAL_BOARD)
    assert(jog(100,100)); assert(jog(-100,0)); assert(jog(-100,0));
    zero_hold(); assert(jog(-100,-100)); assert(jog(-100,0,false));
    zero_hold(); assert(jog(100,100)); assert(jog(100,0,true,3,1));
    zero_hold(); assert(jog(100,100));
    for(int i=0;i<4;i++) assert(jog(100,100,true,1));
    assert(jog(100,0,true,1)); assert(jog(100,0));
    zero_hold(); bus.fail_once=true;
    const unsigned before=bus.sent;
    assert(!jog(100,100)); assert(bus.sent==before+2);
    assert(jog(100,0));
#else
    // 即使错误地传入许可，飞控构建也不能发出非零指令。
    assert(!jog(100,0));
#endif
}
