# P1 board bring-up (bench candidate)

Baseline: Rover-4.5.7 52bed8d542003c4767fea21b0f5a78fe864a377f. Hardware files supplied by project owner. FMU 16 MHz; STM32F103 IOMCU 8 MHz; APJ board ID 2005; application offset 128 KiB.

Changes relative to supplied files: BMP581 SPI device bus SPI4 -> SPI2 to match declared SPI2 pins; four bare BMI088 DRDY labels commented out (not consumed by IMU definitions); use existing 8 MHz lowpolh PWM IOMCU image, omit unavailable 8 MHz DShot image; GPS1_TYPE -> GPS_TYPE for 4.5.7; disable FMU bootloader embedding/flashing in this app-only candidate. No changes to vehicle logic. hwdef-bl.dat retained as supplied, not built/flashed.

Hardware revision, sensor population/orientation, power enable pin polarity, PWM polarity and existing bootloader compatibility must be confirmed on isolated bench. Do not connect propulsion during bring-up. Build success is not hardware validation. Do not force upload if board ID/flash layout differs.
