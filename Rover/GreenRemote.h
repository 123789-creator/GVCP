#pragma once
#include <stdint.h>
#include <string.h>

// No actuator access. Distinct source tags for physical and simulated input.
class GreenSim {
public:
    void ingest(uint32_t ms,uint16_t c3,uint16_t c6,uint16_t c7,uint16_t c8) {
        samples[2]=c3; samples[5]=c6; samples[6]=c7; samples[7]=c8;
        stamp=ms;
        if (c3<900 || c3>2100 || c6>1300 || c6<900 || c7<1700 || c7>2100 ||
            c8<1700 || c8>2100 || (c3>=1460 && c3<=1540)) {
            // Do not let a later packet overwrite a cancel before the next poll.
            blocked=true;
        }
        fresh=true;
    }
    bool new_input() { const bool f=fresh; fresh=false; blocked=false; return f; }
    const char *protocol() const { return "MP"; }
    uint8_t num_channels() const { return 8; }
    int16_t get_rx_link_quality() const { return -1; }
    int read(uint16_t *out,int n) const { if (n<8) { return 0; } memcpy(out,samples,sizeof(samples));return 8; }
    bool expired(uint32_t ms) const { return ms-stamp>=150U; }
    bool blocked=false;
private:
    uint16_t samples[8]{};
    bool fresh=false;
    uint32_t stamp=0;
};
class GreenRemote {
public:
    uint16_t ch[8]{};
    bool valid=false, permit=false, reset_request=false;
    int16_t demand=0, ramp=0;
    uint8_t reason=1;
    int16_t link=-1;
    uint32_t frames=0, resets=0;

    // Preview only. No CAN TX or actuator path. Keep permission distinct
    // from a nonzero shadow request and from live feedback health.
    bool active() const { return valid && permit && demand!=0; }
    template<class Feedback>
    static uint8_t can_check(const Feedback &g,bool attached,uint32_t now) {
        uint8_t mask=0;
        if (!attached) { mask |= 1; }
        for (uint8_t i=0;i<3;i++) {
            if (!(g.seen & (1U<<i)) || now-g.stamp[i]>(i==2 ? 300U : 50U)) {
                mask |= 2U<<i;
            }
        }
        if (!g.advanced || now-g.change_ms>50U) { mask |= 16; }
        if (g.level || g.count || g.code) { mask |= 32; }
        if (g.state!=1 && g.state!=2 && g.state!=4 && g.state!=6) { mask |= 64; }
        return mask;
    }
    void clear(uint8_t why) {
        permit=false;
        primed=false;
        direction=0;
        demand=ramp=0;
        reason=why;
    }
    void lost(uint8_t why) {
        valid=false;
        reset_request=false;
        link=-1;
        memset(ch,0,sizeof(ch));
        clear(why);
    }
    template<class Receiver>
    void poll(Receiver &rx,uint32_t now,bool manual,bool failsafe,bool sim=false) {
        const bool fresh=rx.new_input();
        const char *protocol=rx.protocol();
        link=rx.get_rx_link_quality();
        if (!protocol || strcmp(protocol,sim?"MP":"CRSF") || rx.num_channels()<8 || failsafe || link==0) {
            lost(1); return;
        }
        if (now-last_tick>40U || now-last_rx>=150U) {
            lost(2);
        }
        last_tick=now;
        if (!manual) {
            clear(3);
        }
        if (fresh) {
            if (rx.read(ch,8)!=8 || !range(ch[2]) || !range(ch[5]) ||
                !range(ch[6]) || !range(ch[7])) {
                lost(4); return;
            }
            ++frames;
            last_rx=now;
            valid=true;
            if (ch[7]<1700) {
                if (!reset_request) { ++resets; }
                reset_request=true;
                clear(8); return;
            }
            reset_request=false;
            if (!manual) { clear(3); return; }
            if (ch[5]>1300) { clear(6); return; }
            const int offset=int(ch[2])-1500;
            const int mag=offset<0?-offset:offset;
            const bool centered=mag<=40;
            // The low-to-high transition must occur while continuously
            // centered. A return after motion consumes that permission.
            if (ch[6]<=1300) {
                clear(7);
                primed=centered;
                return;
            }
            // A physical switch can traverse its intermediate position.
            if (ch[6]<1700 && primed && centered && !permit) { return; }
            if (ch[6]<1700 || (!permit && (!primed || !centered))) {
                clear(7); return;
            }
            primed=false;
            permit=true;
            reason=0;
            if (centered) {
                if (direction!=0) { clear(7); }
                demand=ramp=0;
                return;
            }
            const int sign=offset>0?1:-1;
            if (direction && direction!=sign) {
                clear(9); return;
            }
            direction=sign;
            // Signed RPM, 100 rpm simulation ceiling, no K2 current mapping.
            demand=sign*(mag>=500?100:1+(mag-41)*99/459);
        }
        if (!valid || !permit) { return; }
        if (ramp<demand) { ++ramp; }
        else if (ramp>demand) { --ramp; }
    }
private:
    bool primed=false;
    int8_t direction=0;
    uint32_t last_tick=0, last_rx=0;
    static bool range(uint16_t v) { return v>=900 && v<=2100; }
};
