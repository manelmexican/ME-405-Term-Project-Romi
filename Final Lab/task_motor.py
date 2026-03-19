from utime import ticks_us, ticks_ms, ticks_diff
import micropython
import math

S0_INIT      = micropython.const(0)
S1_STOP      = micropython.const(1)
S2_LINE      = micropython.const(2)
S2B_NUDGE    = micropython.const(5)
S3_TURN      = micropython.const(3)
S4_STRAIGHT  = micropython.const(4)
S5_REVERSE   = micropython.const(6)
S6_TURN_LEFT = micropython.const(7)
S7_FORWARD   = micropython.const(8)

# ---- Tune these ----
TURN_COUNTS    = micropython.const(550)
TURN_L_COUNTS  = micropython.const(550)
NUDGE_MS       = micropython.const(650)
REVERSE_MS     = micropython.const(300)
LINE_COUNTS    = micropython.const(10000)
FORWARD_COUNTS = micropython.const(1309)  # ~200mm after left turn

TURN_EFFORT_L   = 15
TURN_EFFORT_R   = -15
TURN_L_EFFORT_L = -15
TURN_L_EFFORT_R = 15
STRAIGHT_EFFORT = -20
REVERSE_EFFORT  = 20
FORWARD_EFFORT  = -20

KP_HEADING = 10.0

class task_motor:

    def __init__(self, mot, enc,
                 line, goFlag,
                 setpointShare, KpShare, KiShare,
                 centroidQueue, centroidTimeQueue,
                 side,
                 my_enc_share,
                 other_enc_share,
                 bumper_share,
                 turn_done_share,
                 line_pos_share,
                 psi_share):

        self._state = S0_INIT
        self._mot = mot
        self._enc = enc
        self._line = line
        self._goFlag = goFlag
        self._setpointShare = setpointShare
        self._KpShare = KpShare
        self._KiShare = KiShare
        self._side = side
        self._center = 5000
        self._centroidQueue = centroidQueue
        self._centroidTimeQueue = centroidTimeQueue
        self._my_enc_share = my_enc_share
        self._other_enc_share = other_enc_share
        self._bumper_share = bumper_share
        self._turn_done = turn_done_share
        self._line_pos_share = line_pos_share
        self._psi_share = psi_share
        self._none_count = 0
        self._target_heading = 0.0
        self._nudge_start = 0
        self._reverse_start = 0

    def _reset(self):
        self._enc.zero()
        self._centroidQueue.clear()
        self._centroidTimeQueue.clear()
        self._none_count = 0

    @staticmethod
    def _heading_error(target, current):
        err = target - current
        while err > math.pi:
            err -= 2 * math.pi
        while err < -math.pi:
            err += 2 * math.pi
        return err

    def run(self):

        while True:

            # ---- INIT ----
            if self._state == S0_INIT:
                self._reset()
                self._mot.set_effort(0)
                self._state = S1_STOP

            # ---- STOP ----
            elif self._state == S1_STOP:
                self._mot.set_effort(0)
                if self._goFlag.get():
                    self._reset()
                    self._turn_done.put(0)
                    self._state = S2_LINE
                    yield self._state
                    continue

            # ---- LINE FOLLOWING ----
            elif self._state == S2_LINE:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                self._enc.update()
                counts = abs(self._enc.get_position())

                if counts >= LINE_COUNTS:
                    self._mot.set_effort(0)
                    self._none_count = 0
                    self._nudge_start = ticks_ms()
                    self._state = S2B_NUDGE
                    yield self._state
                    continue

                if self._side == "left":
                    position = self._line.read_line_position()
                    self._line_pos_share.put(position if position is not None else -1)
                    if position is not None:
                        if self._centroidQueue.full():
                            self._centroidQueue.get()
                            self._centroidTimeQueue.get()
                        self._centroidQueue.put(position)
                        self._centroidTimeQueue.put(ticks_us())
                else:
                    raw = self._line_pos_share.get()
                    position = None if raw < 0 else raw

                if position is not None:
                    error_line = position - self._center

                    if abs(error_line) > 1500:
                        kp_line = 0.006
                    else:
                        kp_line = 0.002

                    steering = kp_line * error_line
                    if steering > 30:
                        steering = 30
                    elif steering < -30:
                        steering = -30

                    base = self._setpointShare.get()

                    if self._side == "left":
                        effort = base + steering
                    else:
                        effort = base - steering

                    if effort > 100:
                        effort = 100
                    elif effort < -100:
                        effort = -100

                    self._mot.set_effort(effort)

            # ---- NUDGE FORWARD AFTER LINE ENDS ----
            elif self._state == S2B_NUDGE:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                if self._side == "left":
                    if ticks_diff(ticks_ms(), self._nudge_start) >= NUDGE_MS:
                        self._mot.set_effort(0)
                        self._enc.zero()
                        self._my_enc_share.put(0)
                        self._turn_done.put(2)
                        self._state = S3_TURN
                    else:
                        self._mot.set_effort(self._setpointShare.get())
                else:
                    if self._turn_done.get() == 2:
                        self._mot.set_effort(0)
                        self._turn_done.put(0)
                        self._enc.zero()
                        self._my_enc_share.put(0)
                        self._state = S3_TURN
                    else:
                        self._mot.set_effort(self._setpointShare.get())

            # ---- RIGHT TURN (leader = left, follower = right) ----
            elif self._state == S3_TURN:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                if self._side == "left":
                    self._enc.update()
                    counts = abs(self._enc.get_position())

                    if counts >= TURN_COUNTS:
                        self._mot.set_effort(0)
                        self._enc.zero()
                        self._my_enc_share.put(0)
                        self._target_heading = self._psi_share.get()
                        self._turn_done.put(1)
                        self._state = S4_STRAIGHT
                    else:
                        self._mot.set_effort(TURN_EFFORT_L)

                else:
                    if self._turn_done.get() == 1:
                        self._mot.set_effort(0)
                        self._turn_done.put(0)
                        self._enc.zero()
                        self._my_enc_share.put(0)
                        self._target_heading = self._psi_share.get()
                        self._state = S4_STRAIGHT
                    else:
                        self._mot.set_effort(TURN_EFFORT_R)

            # ---- STRAIGHT with heading controller (bumper-terminated) ----
            elif self._state == S4_STRAIGHT:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                if self._bumper_share.get():
                    self._mot.set_effort(0)
                    self._bumper_share.put(0)
                    self._enc.zero()
                    self._my_enc_share.put(0)
                    self._turn_done.put(0)
                    self._reverse_start = ticks_ms()
                    self._state = S5_REVERSE
                    yield self._state
                    continue

                self._enc.update()

                current_heading = self._psi_share.get()
                err = self._heading_error(self._target_heading, current_heading)
                correction = KP_HEADING * err

                base = STRAIGHT_EFFORT

                if self._side == "left":
                    effort = base + correction
                else:
                    effort = base - correction

                if effort > 100:
                    effort = 100
                elif effort < -100:
                    effort = -100

                self._mot.set_effort(effort)

            # ---- REVERSE AFTER BUMPER ----
            elif self._state == S5_REVERSE:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                if ticks_diff(ticks_ms(), self._reverse_start) >= REVERSE_MS:
                    self._mot.set_effort(0)
                    self._enc.zero()
                    self._my_enc_share.put(0)
                    self._state = S6_TURN_LEFT
                else:
                    self._mot.set_effort(REVERSE_EFFORT)

            # ---- LEFT TURN IN PLACE (leader = left, follower = right) ----
            elif self._state == S6_TURN_LEFT:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                if self._side == "left":
                    self._enc.update()
                    counts = abs(self._enc.get_position())

                    if counts >= TURN_L_COUNTS:
                        self._mot.set_effort(0)
                        self._enc.zero()
                        self._my_enc_share.put(0)
                        self._turn_done.put(1)
                        self._state = S7_FORWARD
                    else:
                        self._mot.set_effort(TURN_L_EFFORT_L)

                else:
                    if self._turn_done.get() == 1:
                        self._mot.set_effort(0)
                        self._turn_done.put(0)
                        self._enc.zero()
                        self._my_enc_share.put(0)
                        self._state = S7_FORWARD
                    else:
                        self._mot.set_effort(TURN_L_EFFORT_R)

            # ---- FORWARD 200mm THEN STOP ----
            elif self._state == S7_FORWARD:

                if not self._goFlag.get():
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                    yield self._state
                    continue

                self._enc.update()
                counts = abs(self._enc.get_position())

                if counts >= FORWARD_COUNTS:
                    self._mot.set_effort(0)
                    self._state = S1_STOP
                else:
                    self._mot.set_effort(FORWARD_EFFORT)

            yield self._state