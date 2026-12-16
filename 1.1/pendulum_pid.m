function [u, integral_a] = fcn(error_a, pre_error_a, pre_integral_a, error_t, pre_error_t)
    % 1.1
    % PID on the pendulum angle alpha keeps the pendulum upright
    % PD  on the arm angle theta stops the arm drifting away

    % alpha loop
    Kp_a = 35;
    Ki_a = 0.02; 
    Kd_a = 3.5; 
    % theta loop
    Kp_t = -2;     
    Kd_t = -1.3;     
    ts = 0.002;

    integral_a = pre_integral_a + error_a * ts;

    derivative_a = (error_a - pre_error_a)/ts;
    derivative_t = (error_t-pre_error_t)/ts;

    % alpha PID + theta PD
    u = (Kp_a*error_a + Kd_a*derivative_a + Ki_a*integral_a) + (Kp_t*error_t + Kd_t*derivative_t);
end
