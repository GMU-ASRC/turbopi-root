class I2CServo:
    def set_deg(self, deg, limit=True):
        pass

    def set_pulse(self, pulse, use_time=None, limit=True):
        pass

    @property
    def pulse(self) -> int:
        return -321

    @property
    def deg(self) -> int:
        return -123


servos: list[I2CServo] = [I2CServo()]*6