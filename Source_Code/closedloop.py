
# ME 4305 Lab 0x05

class ClosedLoop():

    def __init__(self, gains, setpoint, lower_limit, upper_limit, dt):
        # Initialize inputs
        self.Kp = gains[0]  # Proportional gain
        self.Ki = gains[1]  # Integral gain
        self.setpoint = setpoint
        self.Vmin = lower_limit
        self.Vmax = upper_limit
        self.dt = dt  # Sampling period [s]

        # Discrete integral gain
        self.Ki_dis = self.Ki * self.dt

        # Initialize integral term
        self.integral = 0.0

    def actuation_signal(self, measured_value):

        # Proportional control scheme
        if self.Ki == 0:  # P-only Control
            error = self.setpoint - measured_value

            if error == 0:
                return 0
            else:
                a = self.Kp * error

                if a < self.Vmax and a > self.Vmin:
                    return a
                elif a <= self.Vmin:
                    return self.Vmin
                elif a >= self.Vmax:
                    return self.Vmax
                else:
                    return a

        # Discrete PI Controller
        elif self.Kp != 0 and self.Ki != 0:

            # Step 1: Calculate control error
            error = self.setpoint - measured_value

            #No Step 2  no Kd

            # Step 3: Calculate unsaturated control output
            P = self.Kp * error
            a = P + self.Ki_dis * self.integral

            # Step 4: Apply saturation limits
            if a >= self.Vmax:
                a_star = self.Vmax
            elif a <= self.Vmin:
                a_star = self.Vmin
            else:
                a_star = a

            # Step 5: Calculate saturation residual
            r = a - a_star

            # Step 6: Calculate integration gate 
            if error * r <= 0:
                gamma = 1
            else:
                gamma = 0

            # Step 7: Update discrete integral
            self.integral = self.integral + gamma * error

            Voltage = a_star

        else:
            Voltage = 0

        return Voltage

    def reset(self):
        self.integral = 0.0
