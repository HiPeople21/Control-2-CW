function [u, integral_a] = fcn(error_a, pre_error_a, pre_integral_a, error_t, pre_error_t)

% 1.1
% PID on the pendulum angle alpha keeps the pendulum upright
% PD  on the arm angle theta stops the arm drifting away
%
% Inputs:
%   error_a        - current alpha error (setpoint 0 - measured alpha)
%   pre_error_a    - alpha error from the previous time step   (Unit Delay)
%   pre_integral_a - accumulated alpha integral from previous step (Unit Delay)
%   error_t        - current theta error (setpoint 0 - measured theta)
%   pre_error_t    - theta error from the previous time step   (Unit Delay)
% Outputs:
%   u              - control output (motor voltage, V)
%   integral_a     - updated alpha integral (passed to the next step via Unit Delay)


% PID controller parameters - alpha loop
Kp_a=0;     % Proportional gain (alpha)
Ki_a=0;     % Integral gain (alpha)
Kd_a=0;     % Derivative gain (alpha)
% PD controller parameters - theta loop
Kp_t=0;     % Proportional gain (theta)
Kd_t=0;     % Derivative gain (theta)
ts=0.002;       % Sampling time (in seconds)
% previous integral + error * sample time
integral_a = pre_integral_a + error_a * ts;

% rate of change of each error
derivative_a = (error_a - pre_error_a)/ts;
derivative_t = (error_t-pre_error_t)/ts;

% alpha PID + theta PD
u = (Kp_a*error_a + Kd_a*derivative_a + Ki_a*integral_a) + (Kp_t*error_t + Kd_t*derivative_t);

