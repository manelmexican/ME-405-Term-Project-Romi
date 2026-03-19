from pyb import Pin

class Motor:
    '''Motor driver interface for DRV8838 using PWM + DIR control.'''

    def __init__(self, pwm_channel, dir_pin, nslp_pin):
        '''
        Initializes a motor driver object.

        pwm_channel : pyb.Timer channel configured for PWM
        dir_pin     : Pin name or Pin object for direction
        nslp_pin    : Pin name or Pin object for sleep (enable)
        '''
        self.pwm = pwm_channel
        self.dir = Pin(dir_pin, Pin.OUT_PP)
        self.nslp = Pin(nslp_pin, Pin.OUT_PP)

        # Start disabled (coast)
        self.nslp.low()
        self.pwm.pulse_width_percent(0)

    def set_effort(self, effort):
        '''
        Sets motor effort between -100 and 100.

        Positive effort -> forward
        Negative effort -> reverse
        Zero effort     -> brake
        '''
        # Clamp effort
        if effort > 100:
            effort = 100
        elif effort < -100:
            effort = -100

        # Direction and magnitude
        if effort >= 0:
            self.dir.high()          # Forward
            duty = effort
        else:
            self.dir.low()           # Reverse
            duty = -effort

        self.pwm.pulse_width_percent(duty)

    def enable(self):
        '''
        Enables the motor driver and applies brake mode (0 effort).
        '''
        self.nslp.high()
        self.set_effort(0)

    def disable(self):
        '''
        Disables the motor driver (coast mode).
        '''
        self.pwm.pulse_width_percent(0)
        self.nslp.low()