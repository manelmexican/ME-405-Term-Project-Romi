import micropython

S0_INIT    = micropython.const(0)
S1_WAITING = micropython.const(1)
S2_HIT     = micropython.const(2)

class task_bumper:

    def __init__(self, left_pin, right_pin, bumper_share, period=5):
        """
        left_pin     : Pin object for left limit switch
        right_pin    : Pin object for right limit switch
        bumper_share : Share that gets set to 1 when both switches triggered
        period       : task period in ms (fast so we don't miss a hit)
        """
        self._left  = left_pin
        self._right = right_pin

        self._bumper_share = bumper_share
        self._period = period
        self._state = S0_INIT

    def run(self):

        while True:

            if self._state == S0_INIT:
                self._bumper_share.put(0)
                self._state = S1_WAITING

            elif self._state == S1_WAITING:
                # KW11-2 switches are normally open, pulled up
                # Pin reads LOW when switch is triggered
                left_hit  = not self._left.value()
                right_hit = not self._right.value()

                if left_hit or right_hit:
                    self._bumper_share.put(1)
                    self._state = S2_HIT

            elif self._state == S2_HIT:
                # Stay here until task_motor resets the flag
                if not self._bumper_share.get():
                    self._state = S1_WAITING

            yield self._period