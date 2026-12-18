# Mission Planner 按钮预览

仅用于 P1 单节点联调。GVCP 启用时拦截 MAV_CMD_DO_MOTOR_TEST，始终回报 DENIED，不进入普通 PWM 测试，也不产生运行帧。未启用 GVCP 时保留 Rover 原逻辑，请勿以此测试。

已读到有效 K2 配置、停车帧入队、控制器健康静止时，接受 1 号油门电机的百分比预览，时间 0.2 到 1 秒。按 GVCP_RPM_MAX 换算，低于 100 RPM 或超过读回的配置上限时拒绝。GV_BTN_N 是预览累计次数，GV_BTN_SIM 是临时模拟目标，GV_F_RPM 是反馈。超时、重复请求、零请求、失联、配置无效或停车帧入队失败均结束预览。
