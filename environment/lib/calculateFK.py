import numpy as np
from math import pi


class FK():
    """Forward kinematics for the 7-DOF Franka Emika Panda arm."""

    def __init__(self):
        # Link geometry (meters), from the Panda lab handout.
        self.l0 = 0.141
        self.l1 = 0.192
        self.l2 = 0.195
        self.l3 = 0.121
        self.l4 = 0.0825
        self.l5 = 0.125
        self.l6 = 0.259
        self.l7 = 0.088
        self.l8 = 0.051
        self.l9 = 0.159
        self.l10 = 0.015

    def forward(self, q):
        """
        INPUT:
        q - 1x7 vector of joint angles [q0, q1, q2, q3, q4, q5, q6]

        OUTPUTS:
        jointPositions - 8 x 3 matrix, each row is the [x,y,z] world-frame
                         position of a joint center (base at [0,0,0]).
        T0e            - 4 x 4 homogeneous transform of the end effector in
                         the world frame.
        """
        jointPositions = np.zeros((8, 3))
        T0e = np.identity(4)

        dh_params = [
            [    0,      0.0,  self.l0,            0          ],
            [-pi/2,      0.0,  self.l1,           q[0]        ],
            [ pi/2,      0.0,  0,                 q[1]        ],
            [ pi/2,  self.l4,  self.l2 + self.l3, q[2]        ],
            [-pi/2, -self.l4,  0,                 q[3]        ],
            [ pi/2,      0.0,  self.l5 + self.l6, q[4]        ],
            [ pi/2,  self.l7,  0,                 q[5]        ],
            [    0,      0,    self.l9 + self.l8, q[6] - pi/4 ],
        ]

        for i in range(8):
            alpha, a, d, theta = dh_params[i]
            c_a, s_a = np.cos(alpha), np.sin(alpha)
            c_t, s_t = np.cos(theta), np.sin(theta)
            Ti = np.array([
                [c_t, -s_t * c_a,  s_t * s_a, a * c_t],
                [s_t,  c_t * c_a, -c_t * s_a, a * s_t],
                [0,    s_a,        c_a,       d      ],
                [0,    0,          0,         1      ],
            ])
            T0e = T0e @ Ti
            jointPositions[i] = T0e[:3, 3]
            if i == 2:
                jointPositions[i] = (T0e @ [0, 0, self.l2, 1])[0:3]
            if i == 4:
                jointPositions[i] = (T0e @ [0, 0, self.l5, 1])[0:3]
            if i == 5:
                jointPositions[i] = (T0e @ [0, 0, -self.l10, 1])[0:3]
            if i == 6:
                jointPositions[i] = (T0e @ [0, 0, self.l8, 1])[0:3]

        return jointPositions, T0e

    def get_axis_of_rotation(self, q):
        """3x7 array of world-frame joint rotation axes."""
        Ai_list = self.compute_Ai(q)
        axis_of_rotation_list = np.zeros((3, 7))
        axis_of_rotation_list[:, 0] = [0, 0, 1]
        for i in range(1, 7):
            axis_of_rotation_list[:, i] = Ai_list[i - 1][0:3, 2]
        return axis_of_rotation_list

    def compute_Ai(self, q):
        """Intermediate homogeneous transforms used for the Jacobian axes."""
        Ai_list = []
        T0i = np.identity(4)
        dh_params = [
            [-pi/2,      0.0,  self.l1,           q[0]],
            [ pi/2,      0.0,  0,                 q[1]],
            [ pi/2,  self.l4,  self.l2 + self.l3, q[2]],
            [-pi/2, -self.l4,  0,                 q[3]],
            [ pi/2,      0.0,  self.l5 + self.l6, q[4]],
            [ pi/2,  self.l7,  0,                 q[5]],
        ]
        for i in range(6):
            alpha, a, d, theta = dh_params[i]
            c_a, s_a = np.cos(alpha), np.sin(alpha)
            c_t, s_t = np.cos(theta), np.sin(theta)
            Ti = np.array([
                [c_t, -s_t * c_a,  s_t * s_a, a * c_t],
                [s_t,  c_t * c_a, -c_t * s_a, a * s_t],
                [0,    s_a,        c_a,       d      ],
                [0,    0,          0,         1      ],
            ])
            T0i = T0i @ Ti
            if i == 1:
                adj = np.identity(4); adj[2, 3] = self.l2;  T0i = T0i @ adj
            if i == 3:
                adj = np.identity(4); adj[2, 3] = self.l5;  T0i = T0i @ adj
            if i == 4:
                adj = np.identity(4); adj[2, 3] = -self.l10; T0i = T0i @ adj
            if i == 5:
                adj = np.identity(4); adj[2, 3] = self.l8;  T0i = T0i @ adj
            Ai_list.append(np.copy(T0i))
        return Ai_list
