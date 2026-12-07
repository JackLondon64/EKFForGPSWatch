import numpy as np
class ExtendedKalmanFilter:
    def initialize(self):
        #Will need to tune initial P, Q, and R
        #x should be first measurement
        self.x = np.zeros(5, dtype=float)
        self.P = np.diag([
                        5.0**2,              # x: 5 m uncertainty
                        5.0**2,              # y: 5 m
                        0.2**2,              # vx: 0.2 m/s, if starting stationary
                        0.2**2,              # vy: 0.2 m/s
                        np.deg2rad(15)**2,   # heading: 15 degrees
                    ])
        self.Q = Q = np.diag([
                            1e-4,  # x
                            1e-4,  # y
                            1e-2,  # vx
                            1e-2,  # vy
                            1e-4,  # heading
                        ])
        self.R = np.diag([2.25**2, 2.25**2]) #Might be noisier than reality but that makes our IMU propogation step more important
    def propogate(self, u, dt):
        # x: (np.array for 5 floats) State at the previous timestep [x, y, v_x, v_y, psi]
        # P: (np.array of floats, 5x5) Uncertainty in the state at the previous timestep
        # u: (np.array for 3 floats) a_x, a_y, yaw_rate (w_z)
        # Q: (np.array of floats, 5x5) Process model noise covariance matrix

        #First, rotate body accelerations into global frame
        P = self.P
        Q = self.Q
        x_k = self.x

        x, y, vx, vy, psi = x_k
        ax_watch, ay_watch, wz = u

        axw = ax_watch * np.cos(psi) - ay_watch * np.sin(psi)
        ayw = ax_watch * np.sin(psi) + ay_watch * np.cos(psi)

        #Next, project the state ahead: x_k+1 = g(x_k, u) where g can be nonlinear as its an EKF
        psi_k_1 = psi + dt*wz
        vx_k_1 = vx + axw * dt
        vy_k_1 = vy + ayw * dt
        xk1 = x + vx*dt + 0.5*axw*(dt**2)
        yk1 = y + vy*dt + 0.5*ayw*(dt**2)

        x_k_1 = np.array([xk1, yk1, vx_k_1, vy_k_1, psi_k_1])

        #Next, compute J = dg / dx. Derivation is on the iPad 16722 notes
        #Only "nuance" is the derivatives wrt theta have to be done carefully as axw and ayw are a function of theta and the body watch acceleration
        dax_dpsi = -ax_watch * np.sin(psi) - ay_watch * np.cos(psi)
        day_dpsi =  ax_watch * np.cos(psi) - ay_watch * np.sin(psi)

        J = np.array([
            [1, 0, dt, 0, 0.5 * dt**2 * dax_dpsi],
            [0, 1, 0, dt, 0.5 * dt**2 * day_dpsi],
            [0, 0, 1, 0, dt * dax_dpsi],
            [0, 0, 0, 1, dt * day_dpsi],
            [0, 0, 0, 0, 1],
        ])
        #Project error covariance ahead

        P_k_1 = J @ P @ J.T + Q

        self.x = x_k_1
        self.P = P_k_1

        return x_k_1, P_k_1


    def update(self, y):
        # x: (np.array for 5 floats) propogated state
        # P: (np.array of floats, 3x3) propogated uncertainty in the state
        # y: (np.array for 2 floats) processed? GPS observation of the position (x, y)
        # R: (np.array of floats, 2x2) Measurement model noise covariance matrix
        R = self.R
        x = self.x
        P = self.P
        #First, determine the measurement model, h(x, N(0, R)) which takes the state and determines what the GPS would report. Basically function from predicted state to predicted sensor measurement
        #Doesnt have to be linear but is in our case as the GPS reports x and y which is already part of our state
        C = np.array([[1, 0, 0, 0, 0],
                      [0, 1, 0, 0, 0]])
        #Next, compute Kalman gain. Note that using C here would typically be replaced with jacboian of measurement model. In our case that is C
        K = P @ C.T @ np.linalg.inv(C @ P @ C.T + R)
        #Update the estimate via the measurement
        x_next_hat = x + K @ (y - (C @ x))
        #Similarly update error covariance
        next_P = (np.eye(5) - K @ C) @ P

        self.x = x_next_hat
        self.P = next_P

        return x_next_hat, next_P
    def update_zero_velocity(self):
        # Measurement: vx = 0, vy = 0
        H = np.array([
            [0, 0, 1, 0, 0],
            [0, 0, 0, 1, 0],
        ], dtype=float)

        # Assumed uncertainty of the stationary velocity measurement.
        R_velocity = np.eye(2) * 0.05**2

        P = self.P
        innovation = np.zeros(2) - H @ self.x
        S = H @ P @ H.T + R_velocity
        K = np.linalg.solve(S, H @ P).T

        self.x = self.x + K @ innovation

        A = np.eye(5) - K @ H
        self.P = A @ P @ A.T + K @ R_velocity @ K.T