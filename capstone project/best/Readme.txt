Controller: Feedforward-plus-P
Gains: Kp = 80*I6, Ki = 0
Speed Limit: 0.8 rad/s

This configuration provides smooth, stable convergence without overshoot.
The proportional gain is tuned to eliminate error gradually by midway
through trajectory segment 1. No integral term is used to prevent
overshoot and oscillation.