# EEEE1027 Smart Robot Car

Group E40 project code archive: Arduino Uno, L298N, LCD keypad shield, IR line sensors, wheel encoders, MPU-6050, HC-SR04 and HC-05.

| Project stage | Sketch |
|---|---|
| Week 1 | [Straight-line drive for 10 seconds](Week_1/Week1_Straight_10s_Reconstructed/Week1_Straight_10s_Reconstructed.ino) |
| Week 2 | [Line following and finish detection](Week_2/Week2_Line_Following_Reconstructed/Week2_Line_Following_Reconstructed.ino) |
| Week 3 Task 1 | [Timed stop after ramp](Week_3/Task1_Timed_Stop_After_Ramp/Task1_Timed_Stop_After_Ramp.ino) |
| Week 3 Task 2 | [MPU-6050 ramp navigation](Week_3/Week3_Task2_MPU6050_Ramp_Navigation/Week3_Task2_MPU6050_Ramp_Navigation.ino) |
| Week 3 Task 3 | [Ultrasonic obstacle detection](Week_3/Week3_Task3_HCSR04_Obstacle_Detection/Week3_Task3_HCSR04_Obstacle_Detection.ino) |
| Week 3 Task 4 | [Bluetooth control](Week_3/Week3_Task4_HC05_Bluetooth_Control/Week3_Task4_HC05_Bluetooth_Control.ino) |

## Provenance

Week 1 and Week 2 are retrospective reconstructions, not the original historical sketches. The Week 2 reconstruction uses two active-low homemade sensors and a 250 ms finish confirmation after 20 seconds, matching the group's recorded behaviour. The [earlier mixed-sensor version](Archive/Week2_archived_mixed_sensor_version.ino.txt) is retained separately.

Week 3 files match the supplied updated archive. The timed-stop sketch uses a 4 m distance and 3 s pause. The ramp sketch uses SoftwareWire, a 4 s platform pause and gyroscope-estimated rotation. The ultrasonic sketch uses 15 cm stop and 20 cm resume thresholds; the precise settings in the original demonstration cannot be independently established. Bluetooth uses F/B/L/R/S commands and a 600 ms command timeout.

No new compilation or physical testing was performed. Open each sketch from its matching Arduino IDE folder and verify wiring before running.

Shared group work. This private repository is intended for authorised group members and module staff.
