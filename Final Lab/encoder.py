from time import ticks_us, ticks_diff
from pyb import Timer, Pin

class Encoder:

    def __init__(self, tim, chA_pin, chB_pin):
       
        self.tim = tim

        # Configure timer channels in encoder mode
        self.tim.channel(1, Timer.ENC_AB, pin=Pin(chA_pin))
        self.tim.channel(2, Timer.ENC_AB, pin=Pin(chB_pin))

        # Encoder state variables
        self.position   = 0
        self.prev_count = self.tim.counter()
        self.delta      = 0
        self.dt         = 0

        self.prev_time = ticks_us()

    def update(self):
        
        # Time step
        now = ticks_us()
        self.dt = ticks_diff(now, self.prev_time)
        self.prev_time = now

        # Read current timer count
        count = self.tim.counter()

        # Compute raw delta
        delta = count - self.prev_count

        # Correct for 16-bit counter rollover
        if delta > 32768:
            delta -= 65536
        elif delta < -32768:
            delta += 65536

        # Store results
        self.delta = delta
        self.position += delta
        self.prev_count = count

    def get_position(self):
        ''' Returns the most recent encoder position. '''
        return self.position

    def get_velocity(self):
        ''' Returns encoder velocity in counts per microsecond. '''
        if self.dt > 0:
            return self.delta / self.dt
        else:
            return 0

    def zero(self):
        ''' Resets encoder position to zero.'''
        self.position = 0
        self.prev_count = self.tim.counter()
        self.prev_time = ticks_us()