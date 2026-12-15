

class taskwall:

    S_INIT = 0
    S_WAIT = 1
    S_WALL = 2

    def __init__(self, switchDriver):
        self.switchDriver = switchDriver
        self.state = self.S_INIT

    def enable(self):
        self.switchDriver.run()

    def taskwall_gen_fcn(self):
        while True:

            if self.state == self.S_INIT:
                self.switchDriver.run()
                self.state = self.S_WAIT

            elif self.state == self.S_WAIT:
                pass

        yield

