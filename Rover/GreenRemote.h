#pragma once
#include <stdint.h>
#include <string.h>

// A snapshot in equivalent PWM microseconds. Zero means unavailable.
// Only the adapters know about HAL or MAVLink wire representations.
struct GreenRC {
    enum class Source : uint8_t { NONE=0, HW_CRSF=1, SIM_MAVLINK=2 };
    bool rc_valid=false;
    uint16_t rc_ch[16]{};
    Source rc_source=Source::NONE;
    int16_t rc_lq=-1;
    uint32_t stamp=0;
};

class GreenInput {
public:
    // Preserve order within a scheduler tick. Overflow invalidates the
    // whole batch so an overwritten revoke cannot restore permission.
    GreenRC pending[4]{};
    uint8_t count=0, error=0;
    void flush() { count=error=0; }
    void submit(GreenRC::Source src,uint32_t ms,const uint16_t *raw,uint8_t n,int16_t quality) {
        if (error) { return; }
        if (count>=4 || n<8 || n>16 || !raw) { error=4; return; }
        if (src==GreenRC::Source::NONE || quality==0) { error=1; return; }
        GreenRC f{};
        f.rc_source=src;
        f.rc_lq=quality;
        f.stamp=ms;
        for (uint8_t i=0; i<n; ++i) {
            if (raw[i]>=900 && raw[i]<=2100) { f.rc_ch[i]=raw[i]; }
        }
        // Missing, released and ignored critical fields invalidate the frame.
        if (!f.rc_ch[2] || !f.rc_ch[5] || !f.rc_ch[6] || !f.rc_ch[7]) {
            error=4; return;
        }
        f.rc_valid=true;
        pending[count++]=f;
    }
    void mavlink(uint32_t now,const uint16_t (&values)[16]) {
        submit(GreenRC::Source::SIM_MAVLINK,now,values,16,-1);
    }
    template<class Receiver>
    void hardware(Receiver &rx,uint32_t now,bool failsafe) {
        const bool fresh=rx.new_input();
        const char *name=rx.protocol();
        const int16_t quality=rx.get_rx_link_quality();
        const uint8_t n=rx.num_channels();
        if (!name || strcmp(name,"CRSF") || failsafe || quality==0 || n<8) {
            error=1; return;
        }
        if (!fresh) { return; }
        uint16_t raw[16]{};
        const uint8_t take=n>16 ? 16 : n;
        if (rx.read(raw,take)!=take) { error=4; return; }
        submit(GreenRC::Source::HW_CRSF,now,raw,take,quality);
    }
};

class GreenRemote {
public:
    GreenRC rc;
    bool permit=false, reset_request=false, revoked=false;
    int16_t throttle=0; // -1000..1000, signed normalized stick after deadband
    int16_t demand=0, ramp=0;
    uint8_t reason=1;
    uint32_t frames=0, resets=0;

    // Preview only. No CAN TX or actuator path. Keep permission distinct
    // from a nonzero shadow request and from live feedback health.
    bool active() const { return rc.rc_valid && permit && demand!=0; }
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
        rc=GreenRC{};
        reset_request=false;
        reset_ready=false;
        throttle=0;
        clear(why);
    }
    // One consumer for both transports. No transport-specific control rules.
    void update(GreenInput &in,uint32_t now,bool manual) {
        reset_request=false;
        const bool gap=now-last_tick>40U;
        last_tick=now;
        if (in.error) {
            lost(in.error);
        } else {
            if (gap || !rc.rc_valid || now-rc.stamp>=150U) { lost(2); }
            if (rc.rc_valid && !manual) { clear(3); }
            // CH6 wins even over a reset earlier in the same batch.
            uint8_t first=0;
            for (uint8_t i=0;i<in.count;i++) {
                if (in.pending[i].rc_ch[5]>1300) { first=i; break; }
            }
            for (uint8_t i=first;i<in.count;i++) {
                const GreenRC &next=in.pending[i];
                if (!next.rc_valid || now-next.stamp>=150U) { lost(2); break; }
                if (rc.rc_valid && rc.rc_source!=next.rc_source) { lost(5); break; }
                rc=next;
                ++frames;
                consume(manual);
                // No later frame may countermand a reset or cancellation
                // in the same tick. Re-priming needs a subsequent tick.
                if (reason==6 || reason==8 || reason==9) { break; }
            }
        }
        in.flush();
        if (!rc.rc_valid || !permit) { return; }
        if (ramp<demand) { ++ramp; }
        else if (ramp>demand) { --ramp; }
    }
private:
    bool primed=false, reset_ready=false;
    int8_t direction=0;
    uint32_t last_tick=0;

    void consume(bool manual) {
        const uint16_t *ch=rc.rc_ch;
        const int offset=int(ch[2])-1500;
        const int mag=offset<0 ? -offset : offset;
        const bool centered=mag<=40;
        const int sign=offset>0 ? 1 : -1;
        throttle=centered ? 0 : sign*(mag>=500 ? 1000 : (mag-40)*1000/460);
        const bool stop_request=ch[7]<1700;
        const bool falling=reset_ready && stop_request;
        reset_ready=!stop_request;
        if (ch[5]>1300) {
            reset_ready=false;
            revoked=true;
            clear(6); return;
        }
        if (stop_request) {
            clear(8);
            if (falling && centered && manual && !revoked) {
                reset_request=true;
                ++resets;
            }
            return;
        }
        if (!manual) { clear(3); return; }
        if (revoked) {
            if (!centered || ch[6]>1300) { clear(6); return; }
            revoked=false;
        }
        if (ch[6]<=1300) {
            clear(7);
            primed=centered;
            return;
        }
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
        if (direction && direction!=sign) { clear(9); return; }
        direction=sign;
        // Preserve R2's signed 1..100 rpm preview at all stick positions.
        demand=sign*(mag>=500 ? 100 : 1+(mag-41)*99/459);
    }
};
