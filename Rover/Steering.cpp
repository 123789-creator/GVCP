#include "Rover.h"

/*****************************************
    Set the flight control servos based on the current calculated values
*****************************************/
void Rover::set_servos(void)
{
    if (g2.gvcp.enabled()) {
        // local driving uses CAN; keep the legacy PWM motor path disarmed
        g2.motors.set_throttle(0);
        g2.motors.set_steering(0);
        g2.motors.set_lateral(0);
        g2.motors.output(false, 0.0f, G_Dt);
        return;
    }

    // send output signals to motors
    if (motor_test) {
        motor_test_output();
    } else {
        // get ground speed
        float speed;
        if (!g2.attitude_control.get_forward_speed(speed)) {
            speed = 0.0f;
        }

        g2.motors.output(arming.is_armed(), speed, G_Dt);
    }
}
