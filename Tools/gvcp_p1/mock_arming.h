// Compile real monitor/startup methods against a simulated Rover arming backend.
namespace AP_Notify { struct { bool pre_arm_check=true; } flags; }
namespace SRV_Channels {
    static bool estop=false;
    bool get_emergency_stop(){return estop;}
}
struct {
    struct { unsigned bits=0; } failsafe;
    struct { GVCP gvcp; } g2;
    int mode_manual=0;
    int *control_mode=&mode_manual;
} rover;
struct AP_Arming_Rover {
    enum class Method { GVCP_LOCAL, MAVLINK };
    enum class Required { NO, YES };
    Required arming_required() const {return Required::YES;}
    int checks_to_perform=1;
    bool armed=false;
    bool permit=true;
    unsigned attempts=0;
    void gvcp_monitor();
    void gvcp_startup();
    #include "request.inc"
    bool arm(Method method,bool checks) {
        assert(checks); ++attempts;
        #include "jump_check.inc"
        if (!permit) return false;
        armed=true;
        #include "jump_clear.inc"
        gvcp_cancel_restart();
        return true;
    }
    bool disarm(Method,bool) {
        gvcp_cancel_restart();
        rover.g2.gvcp.stop();
        armed=false;
        return true;
    }
};
#include "monitor.inc"
