# GVCP V1 local manual bench
Base: Rover 4.5.7, P1 SULILGH7-P1-P2. Retain IOMCU firmware and native AP_HAL, AP_Param, AP_CANManager, AP_Scheduler and GCS. No remote control, brake input, BMS or navigation development.

## Hardware
- CN4 pin 2: conditioned pedal signal, PF13 ADC2 channel 2, board scaling 2. CN4 pin 8: GND. Never apply vehicle supply.
- FMU OUT7/8 (PH6/PH9, GPIO 56/57): dedicated active-high forward/reverse inputs. OUT7/8 are no longer PWM outputs even with GVCP disabled. Verify PCB wiring, TXS0108E behavior and external conditioning before connection. Define open/disconnected state externally; never apply 12/24 V.
- CAN1: 500 kbit/s classic extended CAN, nodes EF/F0, based on K2_10KW refactor/k2-v169 interface/mx_ged.c and mx_ged_protocol.h.
- No bootloader or IOMCU changes.

## Test
1. Disconnect traction power and PWM loads. Upload APJ, back up parameters.
2. Set CAN_P1_DRIVER=1, CAN_P1_BITRATE=500000, CAN_D1_PROTOCOL=15, CAN_P2_DRIVER=0, GVCP_ENABLE=1. Reboot. Select Manual. Existing stored parameters are not overwritten.
3. Read NAMED_VALUE_FLOAT in MAVLink Inspector. GV_VOLT is scaled external input; GV_GEAR 0 neutral / 1 forward / 2 reverse / 3 invalid. Check disconnect, transition and conflicts. GV_VALID requires calibrated guard bands.
4. Set GVCP_THR_MIN/MAX to measured endpoints if within 0.2..4.8 V with at least 0.5 V span. No actual pedal range is assumed. Test GV_THR and GV_VALID.
5. Use isolated CAN equipment: verify STOP frame 00 7D 00 7D 00 00 00 xx for IDs 0x0C01EFD0 and 0x0C01F0D0. Emulate status IDs 0x1801D0EF/0x1802D0EF and 0x1801D0F0/0x1802D0F0. Both status frames must be fresh and fault-free for each motor.
6. Set a small GVCP_IQ_MAX for preview. After valid gear, released pedal and both motors reporting zero speed for 300 ms, GV_IQ_REQ follows 0.4*x + 0.6*x*x and rise limit. Neutral, conflict, changed gear, invalid pedal, stale feedback or faults clear preview.
7. No positive or negative current can be transmitted in this build. GVCP arming is deliberately blocked. Verify pedal wiring, motor direction, motor-side timeout and independent physical stop/enable before any drive-enabled firmware. Do not use on a vehicle. The K2 historical 1.5 s timeout is not an adequate assumption for vehicle safety.

## Style
Use AP_Param subgroup with stable indices, AP_CANManager protocol registration, native HAL interfaces, 100 Hz scheduler task and named MAVLink diagnostics. No additional threads or frameworks.
