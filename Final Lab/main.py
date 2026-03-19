from motor import Motor
from encoder import Encoder
from task_motor import task_motor
from task_bumper import task_bumper
from task_imu import task_imu
from task_share import Share, Queue
from cotask import Task, task_list
from linesensor import LineSensor
from bno055 import BNO055
from gc import collect
import pyb
from pyb import Pin, Timer

# ---------------- TIMERS ----------------
tim1 = Timer(1, freq=20000)
tim8 = Timer(8, freq=20000)

tim2 = Timer(2, period=0xFFFF, prescaler=0)
tim3 = Timer(3, period=0xFFFF, prescaler=0)

ch1 = tim1.channel(2, pyb.Timer.PWM, pin=Pin('D8', mode=Pin.OUT_PP))
ch2 = tim8.channel(2, pyb.Timer.PWM, pin=Pin('D9', mode=Pin.OUT_PP))

# ---------------- MOTOR & ENCODER ----------------
leftMotor  = Motor(ch1, dir_pin='D7',  nslp_pin='D10')
rightMotor = Motor(ch2, dir_pin='D12', nslp_pin='D11')

leftEncoder  = Encoder(tim2, pyb.Pin.cpu.A0, pyb.Pin.cpu.B3)
rightEncoder = Encoder(tim3, pyb.Pin.cpu.B4, pyb.Pin.cpu.B5)

# ---------------- I2C + IMU ----------------
i2c = pyb.I2C(2, pyb.I2C.CONTROLLER, baudrate=100000)
pyb.delay(700)
print("I2C scan:", i2c.scan())
imu = BNO055(i2c)

# ---------------- SHARED VARIABLES ----------------
setpointShare = Share("f", name="Setpoint")
KpShare       = Share("f", name="Kp")
KiShare       = Share("f", name="Ki")

centroidQueue     = Queue("f", 300, name="Centroid")
centroidTimeQueue = Queue("L", 300, name="Centroid Time")

bumperFlag    = Share("B", thread_protect=False, name="Bumper")
bumperFlag.put(0)

leftEncShare  = Share("f", thread_protect=False, name="Left Enc")
rightEncShare = Share("f", thread_protect=False, name="Right Enc")
leftEncShare.put(0.0)
rightEncShare.put(0.0)

turnDoneShare = Share("B", thread_protect=False, name="Turn Done")
turnDoneShare.put(0)

linePosShare  = Share("f", thread_protect=False, name="Line Pos")
linePosShare.put(-1)

psi_share     = Share("f", thread_protect=False, name="psi")
psi_dot_share = Share("f", thread_protect=False, name="psi_dot")

# ---------------- LINE SENSOR ----------------
pins = [
    'B0','A4','C0','C1','C5',
    'A5','B1','C4','C2','C3','A1'
]

line = LineSensor(pins, samples=4)
print("Calibrating... Move robot over line and background")
line.calibrate()
print("Done calibrating")

goFlag = Share('B', thread_protect=False)
goFlag.put(1)

setpointShare.put(-30.0)
KpShare.put(0.0)
KiShare.put(0.0)

# ---------------- TASKS ----------------
leftMotorTask = task_motor(
    leftMotor, leftEncoder,
    line, goFlag,
    setpointShare, KpShare, KiShare,
    centroidQueue, centroidTimeQueue,
    side="left",
    my_enc_share=leftEncShare,
    other_enc_share=rightEncShare,
    bumper_share=bumperFlag,
    turn_done_share=turnDoneShare,
    line_pos_share=linePosShare,
    psi_share=psi_share
)

rightMotorTask = task_motor(
    rightMotor, rightEncoder,
    line, goFlag,
    setpointShare, KpShare, KiShare,
    centroidQueue, centroidTimeQueue,
    side="right",
    my_enc_share=rightEncShare,
    other_enc_share=leftEncShare,
    bumper_share=bumperFlag,
    turn_done_share=turnDoneShare,
    line_pos_share=linePosShare,
    psi_share=psi_share
)

imuTask = task_imu(imu, psi_share, psi_dot_share)

# ---------------- BUMPER PINS ----------------
leftBumperPin  = Pin(pyb.Pin.cpu.B2, Pin.IN, Pin.PULL_UP)
rightBumperPin = Pin(pyb.Pin.cpu.C13, Pin.IN, Pin.PULL_UP)

bumperTask = task_bumper(leftBumperPin, rightBumperPin, bumperFlag)

# ---------------- ENABLE MOTORS ----------------
leftMotor.enable()
rightMotor.enable()

# ---------------- SCHEDULER ----------------
task_list.append(Task(leftMotorTask.run,
                      name="Left Motor",
                      priority=2, period=20, profile=True))

task_list.append(Task(rightMotorTask.run,
                      name="Right Motor",
                      priority=2, period=20, profile=True))

task_list.append(Task(imuTask.run,
                      name="IMU",
                      priority=2, period=20, profile=True))

task_list.append(Task(bumperTask.run,
                      name="Bumper",
                      priority=3, period=5, profile=False))

collect()

while True:
    try:
        task_list.pri_sched()
    except KeyboardInterrupt:
        leftMotor.disable()
        rightMotor.disable()
        break