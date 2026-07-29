Controller: Feedforward-plus-P
Gains: Kp = 100*I6, Ki = 0.01
Speed Limit: 0.8 rad/s
2,1,0
0,-2,pi/4
This configuration provides smooth, stable convergence without overshoot.
The proportional gain is tuned to eliminate error gradually by midway
through trajectory segment 1. 0.001 integral term is used 