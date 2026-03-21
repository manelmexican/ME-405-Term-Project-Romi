# ME-405-Term-Project-Romi
Files which support the ME405 mechatronics course at Cal Poly State University, SLO.

Demo of our robot "Oil Spill" during our in-lab time trials: https://youtu.be/zeJCILEcNh8?si=rC6UdLYrefy9bwi2

![0](https://github.com/user-attachments/assets/6ce85950-431d-4204-920d-94e866bf75e5)

Romi Robot — Autonomous Track Navigation ME 405 | Cal Poly


Overview

This project implements a fully autonomous navigation program for a Pololu Romi robot platform. The robot completes a predefined track without any human input after calibration and startup.

The robot performs the following sequence:
1.	Line Following — follows a curved track using an 11-sensor reflectance array and a dual-gain proportional controller
2.	Grid Entry — transitions off the line and drives straight into a parking grid using an IMU-based heading controller to       stay on course
3.	Parking — detects the wall using limit switch bump sensors, reverses, and rotates to exit the parking space
4.	Slalom Line Following — re-acquires a second line and follows a wavy slalom path using a tuned proportional controller
5.	Dashed Line Detection — detects the end of the slalom via a dashed line pattern and performs a 180° in-place rotation
6.	Return to Start — navigates back to the starting position to complete the full track
The program is built on a cooperative multitasking architecture using a priority scheduler, with inter-task communication handled through shared variables and queues. All navigation decisions are made in real time using sensor feedback from the line sensor array and IMU.


Hardware

•	Pololu Romi 32U4 chassis

•	STM32 Nucleo microcontroller

•	Pololu QTRX-HD-11A 11-sensor reflectance array

•	BNO055 9-DOF IMU (I2C)

•	Two QiAOH KW11-2 limit switch bump sensors

•	Dual DC motors with quadrature encoders



Mechanical Design

The mechanical design of the Romi robot was designed to be simple, making use of the existing mounting holes on the Romi chassis to mount all the robot's components without any custom-made parts. 

The line sensor array and limit switches were mounted directly to the chassis using screws and standoffs, matching the existing mounting holes on both the sensors and the chassis. 

The most significant mechanical design change made during the development process was in relation to the height of the line sensor array relative to the ground surface. Initially, it had been set to a height of 10mm relative to the ground surface. However, it was found that after lowering it to a height of 3mm relative to the ground surface, the readings were more consistent. This had a significant impact on line following capability over the entire track. 

Wire management was mainly done by taping the wires to the side of the chassis to ensure they were clear of the wheels. This ensures that there is no interference during the operation of the robot. Other than that, no major mechanical modifications were made to the standard Romi robot platform.
 

Electrical Design

The Romi robot is powered by six AA batteries mounted in the chassis battery holder, which provides approximately 9V to the system. The STM32 Nucleo board is mounted directly on top of the Romi chassis and interfaces with all sensors and actuators through jumper wires connected to its GPIO pins.

Motors and Encoders

The two DC motors are driven through the Romi's onboard DRV8838 motor drivers using PWM signals and direction pins from the Nucleo. The motor control cables use three wires each (green, blue, yellow) with heatshrink splices, and are approximately 8 inches long with a 3 inch split at the motor end. The quadrature encoders are wired directly to the Nucleo using hardware timer pins capable of encoder mode. Each encoder cable uses two signal wires (yellow and blue) with a crossed heatshrink splice to correct for connector orientation.

Line Sensor

The Pololu QTRX-HD-11A line sensor array uses 11 analog signal wires connected to ADC-capable GPIO pins on the Nucleo, plus additional wires for power (3.3V) and ground. The emitters are always on, tied directly to 3.3V, with no external control pin required.

IMU

The BNO055 9-DOF IMU communicates with the Nucleo over I2C (pins SDA and SCL) at 100kHz. It is powered from the Nucleo's 3.3V output. No level shifting was required since both the Nucleo and BNO055 operate at 3.3V logic. The IMU is initialized in NDOF fusion mode, which provides absolute heading in degrees that is then converted to radians in software. Yaw rate is also read from the gyroscope for optional use.

Bump Sensors

The two limit switches are wired with one wire soldered to ground and one to a digital GPIO pin on the Nucleo. The Nucleo's internal pull-up resistors are enabled in software, so the pin reads high normally and drops low when the switch is pressed. Left bumper is connected to pin PB2 and right bumper to PC13.

Software Architecture

The software is written in MicroPython and runs on the STM32 Nucleo microcontroller. It is organized around a cooperative 
multitasking framework that schedules multiple concurrent tasks without requiring an operating system or interrupts.

Cooperative Multitasking

The program uses a priority-based cooperative scheduler implemented in cotask.py. Each task is a Python generator function that yields control back to the scheduler after each execution cycle. The scheduler runs each task at its assigned period and priority, ensuring time-sensitive tasks like the bumper check run more frequently than lower priority tasks.

The task periods and priorities are as follows:

Left Motor Task — priority 2, period 20ms 

Right Motor Task — priority 2, period 20ms 

IMU Task — priority 2, period 20ms 

Bumper Task — priority 3, period 5ms

The bumper task runs at the highest priority and shortest period to ensure wall contact is detected as quickly as possible.

Inter-Task Communication

Tasks communicate through shared variables and queues implemented in task_share.py. These are thread-safe objects that allow 
data to be passed between tasks without race conditions. 

The key shared variables used are:

goFlag — signals all tasks to start or stop setpointShare — base motor effort for line following 

linePosShare — line sensor centroid published by left motor, read by right motor 

turnDoneShare — synchronization flag for leader/follower turn coordination 

bumperFlag — set by bumper task when a switch is triggered 

psi_share — IMU heading in radians published by IMU task 

psi_dot_share — IMU yaw rate in radians per second

File Structure

The project is organized into the following files:

main.py — initializes hardware, creates shared variables, instantiates tasks, runs scheduler 

task_motor.py — motor control state machine, line following, turning, all navigation logic 

task_imu.py — reads BNO055 heading and yaw rate, publishes to shares 

task_bumper.py — reads limit switch pins, sets bumper flag when triggered 

motor.py — low level motor driver interface for DRV8838 

encoder.py — quadrature encoder driver using hardware timer in encoder mode 

linesensor.py — QTRX-HD-11A driver, calibration, centroid calculation 

bno055.py — BNO055 IMU driver over I2C
 
State Machine

All the navigation logic is contained in a single finite state machine implemented in task_motor.py. Two instances of the same class are running concurrently, one for the left motor and one for the right motor, and they are synchronized through shared variables in a leader/follower pattern where the left motor always leads and indicates to the right motor when to follow.

Leader/Follower Synchronization

For all states where the two motors need to be coordinated (turns, nudges, forward motion), the left motor is responsible for the transition condition (counts or timer) and sets a signal value in turnDoneShare when it is done. The right motor polls turnDoneShare and makes its transition when it sees the signal. This ensures that both motors always start and stop together, regardless of scheduling jitter.

States

S0 INIT — Runs once on startup. Zeros encoders, clears queues, sets effort to zero, transitions to S1.

S1 STOP — Holds both motors at zero effort. Waits for goFlag to be set before transitioning to S2. This is also the state 
the robot returns to after completing the full track or when goFlag is cleared.

S2 LINE — First line following segment. The left motor reads the line sensor centroid and publishes it to linePosShare. The 
right motor reads from that share. A dual-gain proportional controller steers both motors — low gain (0.002) on straight sections, higher gain (0.006) through the curve. Transitions to S2B when encoder counts reach LINE_COUNTS (~1535mm).

S2B NUDGE — Drives both motors straight forward for NUDGE_MS milliseconds after the first line ends. This positions the robot correctly at the grid edge before the right turn. Uses leader/follower sync with turnDoneShare = 2.

S3 TURN — 90 degree right in-place turn using encoder counts (TURN_COUNTS = 550). Left motor leads, signals right with turnDoneShare = 1. Records IMU heading at end of turn as target for the straight segment.

S4 STRAIGHT — Drives straight across the parking grid using an IMU heading controller. Records target heading at entry, corrects left and right motor effort each tick based on heading error. Terminates when bumper flag is set by the bumper task.

S5 REVERSE — Reverses both motors at fixed effort for REVERSE_MS milliseconds after bumper contact. Transitions to S6 when timer expires.

S6 TURN LEFT — 90 degree left in-place turn using encoder counts (TURN_L_COUNTS = 500). Same leader/follower pattern as S3 but with opposite motor directions. Transitions to S7 when complete.

S7 FORWARD — Drives both motors straight forward for FORWARD_COUNTS encoder counts (~250mm) to reach the second line junction. Uses leader/follower sync.

S8B JCT TURN — 90 degree right in-place turn at the junction using JCT_TURN_COUNTS = 400. Slightly shorter than the first right turn due to different positioning. Transitions to S8 when complete.

S8 LINE2 — Second line following segment for the wavy slalom path. Same structure as S2 but uses LINE2_EFFORT = -15 for speed and a tuned proportional controller with threshold at 750 units. Triggers a 180 degree turn immediately on the first None reading from the line sensor, indicating the dashed line end marker has been reached.

S10 TURN 180 — 180 degree in-place rotation using TURN_180_COUNTS = 1100 (approximately 2x the 90 degree turn counts). Uses separate effort values TURN_180_EFFORT_L and TURN_180_EFFORT_R to ensure true in-place rotation. Disables both motors when complete.

Controllers and Sensors

Line Sensor — QTRX-HD-11A

The Pololu QTRX-HD-11A is an 11-sensor analog reflectance array. Each sensor emits infrared light and measures the reflected intensity. Black tape absorbs light and returns a low value, while the white floor reflects it and returns a high value.

At startup the sensor runs a 3 second calibration routine. During this window the robot must be swept slowly over both the black tape and the white floor surface so each sensor can record its minimum and maximum ADC values. All subsequent readings are normalized between 0 and 1000 using these stored values:

value = (raw - min) * 1000 / (max - min)

The normalized values are then used to compute a centroid position between 0 and 10000, where 5000 represents the line directly under the center of the array:

position = sum(value[i] x i x 1000) / sum(value[i])

If no sensors detect the line, the denominator is zero and the function returns None, which is used as a trigger condition in several states.

Only the left motor task reads the sensor each scheduler tick and publishes the result to linePosShare. The right motor task reads from that share. This prevents the sensor from being read twice per cycle which was found to cause jerky steering behavior.

Line Following Proportional Controller

The line following controller is a proportional controller that computes a steering correction from the centroid error:

error = position - 5000 steering = kp x error

Two gain levels are used depending on how far the centroid is from center. On straight sections where the error is small, a low gain is used to prevent overcorrection and oscillation. On curves where the error is large, a higher gain is used to track the tighter radius:

If error greater than 1500: kp = 0.006 (curve) Otherwise: kp = 0.002 (straight)

The steering correction is applied asymmetrically, added to the left motor setpoint and subtracted from the right, or vice versa depending on which side the line is on. This speeds up the inside wheel and slows the outside wheel to create a smooth turning motion while maintaining forward progress.

The second line following segment uses the same structure but with tuned values of kp = 0.010 (curve) and kp = 0.003 (straight) with a threshold of 750, and a slower base speed to handle the tighter wavy slalom path more consistently.

IMU Heading Controller

The BNO055 is a 9-DOF sensor that runs onboard sensor fusion in NDOF mode, combining accelerometer, gyroscope, and magnetometer data to produce an absolute heading angle. The heading is read in degrees and converted to radians in task_imu.py, then published to psi_share every 20ms.

The heading controller is used during S4 STRAIGHT to keep the robot driving straight across the parking grid. At the start of S4 the current heading is recorded as the target:

target_heading = psi_share.get()

Each tick the current heading is compared to the target and the error is wrapped to the range negative pi to pi to handle the 0 to 2pi boundary:

err = target minus current while err greater than pi: err minus = 2 x pi while err less than negative pi: err plus = 2 x pi

A proportional correction is then applied in opposite directions to the two motors:

correction = KP_HEADING x err left effort = base + correction right effort = base minus correction

If the robot drifts left the heading increases, the error becomes negative, and the correction slows the left motor and speeds up the right to steer back. KP_HEADING = 10.0 was found to provide adequate correction without oscillation.

Bump Sensors

The two limit switches are wired to GPIO pins PB2 and PC13 with internal pull-up resistors enabled. The pins read high normally and drop to low when a switch is pressed against the wall. The bumper task runs at 5ms period and highest priority to ensure contact is detected quickly. When either switch is triggered the bumperFlag share is set to 1, which is checked at the top of S4 STRAIGHT every 20ms.

Encoder Based Navigation

All turns and fixed distance moves use quadrature encoder counts rather than time. The Romi encoders provide 1440 counts per revolution. With a wheel diameter of 70mm the circumference is approximately 220mm, giving a resolution of about 0.15mm per count. This makes navigation independent of battery voltage. As batteries drain and motors slow down, the robot still travels the correct distance before transitioning states.

Results

The robot was unable to complete the course but was quick to complete the portions of the course that it did manage to cover. It managed to reach checkpoint 4 of the track in 36 seconds, which is on track for a sub-1-minute end time if it were able to complete the entire course. It consistently sped through the four checkpoints, with most of the errors existing on checkpoint 2 specifically. Our robot had trouble moving on past checkpoint 4 since it had a hard time turning itself completely around to continue the track.

Its line reading was very consistent despite it oscillating repeatedly due to it overcorrecting its position when not aligned with the track. It followed the line effortlessly, regardless of the alignment of the track. On the sharp angle at checkpoint 2, we did have to raise the Kp value to get a harder turn before reducing it back down to allow smooth corrections on the windy path between checkpoints 2 and 3.

Once it got to the garage section of the track, the hard coded movement was very consistent and only had minimal errors when testing. The bumper sensors worked as intended, signaling our robot to reverse and turn consistently during every run. We did, however, have an issue with our robot detecting the line again afterwards and following the correct path.

Reflection

This Romi robot design was successful in demonstrating the effectiveness of combining sensor feedback with a state machine to navigate and complete a complex track. The use of proportional control for line following allowed the robot to follow the track accurately and stay aligned through a variety of different turns. Adjusting the Kp value proved to be effective in handling the sharp corner. Without the adjustment, the initial lower Kp value would have been insufficient, causing the robot to veer off course.

The use of limit switches as our bump sensors was also effective in the design of the robot due to their simplicity in implementation. They were able to provide reliable and immediate feedback when bumping into the wall, which allowed the robot to correct its positioning by reversing and turning to face the track again. Due to the simplicity of the switches, they required little calibration and performed exceptionally well.

However, the robot had limitations such as its reliance on hard-coded movements to navigate through the garage portion of the track. Although navigation was consistent, it lacked adaptability and relied on proper positioning to complete.
Additionally, the line sensor displayed oscillatory behavior due to overcorrection at higher Kp values. Increasing the Kp value of the motors improved responsiveness to sharp corners while introducing instability on straighter segments of the track. This highlights the tradeoff between responsiveness and stability in proportional control while showcasing that there is no single optimal Kp value that would be successful in completing the track in its entirety.

If we were to continue the project, we could make multiple improvements on the robot. Implementing a line-reacquisition state would allow the robot to actively search for the line if it were to deviate from the line, rather than relying on hard-coded movements to find its way back. Incorporating encoder or IMU feedback further would also help in improving consistency and reducing drift.

Overall, this project highlighted the importance of balancing open-loop and closed-loop control strategies. While hard-coded movements can simplify certain tasks and aid in navigating tricky portions of the track, robust navigation in those environments would require continuous feedback and adaptability. 

Wiring chart

StM32 Board:

D8 --> Left Motor PWM

D7 --> Left Motor DIR

D10 --> Left Motor nSLP

D9 --> Right Motor PWM

D12 --> Right Motor DIR

D11 --> Right Motor nSLP

A0 --> Left Encoder A

B3 --> Left Encoder B

B4 --> Right Encoder A 

B5 --> Right Encoder B

B2 --> Left Bumper

C13 --> Right Bumper

Motors:

OUT --> Left/Right motor terminals

VCC --> 3.3V

GND --> GND

Left Encoder:

A channel --> A0

B channel --> B3

VCC --> 5V

GND --> GND

Right Encoder:

A channel --> B4

B channel --> B5

VCC --> 5V

GND --> GND

Bumper Sensor (each):

COM --> GND

NO --> B2, C13

NC --> Not connected

Line Sensor:

Sensor Outputs --> B0, A4, C0, C1, C5, A5, B1, C4, C2, C3, A1

VCC --> 3.3V

GND --> GND

Emitter Control --> Always ON

IMU (BNO055):

I2C(2)

SCL --> PB10

SDA --> PB11

IMU SDA --> SDA -->I2C(2)

IMU SCL --> SCL -->I2C(2)

VCC --> 3.3V

GND --> GND


Diagrams

<img width="975" height="1239" alt="image" src="https://github.com/user-attachments/assets/516cee3f-15b5-48cb-8753-43e9e33185a6" />

Task diagram for Romi

<img width="715" height="605" alt="image" src="https://github.com/user-attachments/assets/57f7306e-c21f-4d0b-b34a-941159f72c57" />

FSM for task_motor.py

![task_IMU FSM](https://github.com/user-attachments/assets/700fd01e-5970-4707-a131-a9acb6e4104b)

FSM for task_imu.py

<img width="380" height="780" alt="image" src="https://github.com/user-attachments/assets/ef1aca01-1a4f-4c12-b6bf-f6cba089a572" />

FSM for task_observer.py

![task_bumper FSM](https://github.com/user-attachments/assets/e6f09bf5-4cc9-4aaf-9b92-cfad4046f5e4)

FSM for task_bumper.py

<img width="975" height="294" alt="image" src="https://github.com/user-attachments/assets/e0d3be0b-4945-4213-8a50-530e7330f847" />

Block diagram for Control Structure


