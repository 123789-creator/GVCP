#pragma once
#include <stdint.h>
#include <string.h>

// No actuator access. Only physical HAL RC input, never MAVLink overrides.
class GreenRemote {
public:
    uint16_t ch[8]{};
    bool valid=false, permit=false, reset_request=false;
    int16_t demand=0, ramp=0;
    uint8_t reason=1;
    int16_t link=-1;
    uint32_t frames=0, resets=0;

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
        memset(ch,0,sizeof(ch));
        clear(why);
    }
    template<class Receiver>
    void poll(Receiver &rx,uint32_t now,bool manual,bool failsafe) {
        const bool fresh=rx.new_input();
        const char *protocol=rx.protocol();
        link=rx.get_rx_link_quality();
        if (!protocol || strcmp(protocol,"CRSF") || rx.num_channels()<8 || failsafe || link==0) {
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
            if (ch[6]<=1300) {
                clear(7);
                primed=centered;
                return;
            }
            if (ch[6]<1700 || (!permit && (!primed || !centered))) {
                clear(7); return;
            }
            primed=false;
            permit=true;
            reason=0;
            if (centered) {
                demand=ramp=0;
                // Require a fresh neutral low/high permit sequence for reversal.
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
