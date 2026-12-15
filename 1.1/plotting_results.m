% 1.1: PID balance results 
% Gets the logged data
if ~exist('out','var')
    load("pid_final_run.mat")
end
theta_log = out.theta_log;
alpha_log = out.alpha_log;
u_log     = out.u_log;
t = alpha_log(:,1);   % time
theta = theta_log(:,2);   % arm angle 
alpha = alpha_log(:,2);   % pendulum angle 

% time from when balance is activated
k0 = find(abs(alpha)<=10, 1);

t = t(k0:end) - t(k0);
theta = theta(k0:end);
alpha = alpha(k0:end);

t_ss = 2;              
ss = t >= t_ss;

e_max = max(abs(alpha(ss))); 
e_rms = rms(alpha(ss)); 

fprintf('Balanced for %.1f s\n', t(end));
fprintf('Steady-state max |alpha| = %.3f deg (limit 0.6)\n', e_max);
fprintf('Steady-state RMS alpha   = %.3f deg\n', e_rms);

figure;

subplot(2,1,1);
plot(t(ss), theta(ss), 'b'); grid on;
ylabel("theta (deg)");
xlabel("Time (s)");
title("Theta over time");
xlim([t_ss t(end)]);
xlabel("Time since balance control enabled (s)");
ylim([-15 5])
subplot(2,1,2);
plot(t(ss), alpha(ss), 'b'); hold on; grid on;
ylabel("alpha (deg)");
xlabel("Time (s)");
yline(0.6,'r--', "+0.6 limit");
yline(-0.6,'r--', "-0.6 limit");
title(sprintf('Pendulum angle \\alpha(t): steady-state max |\\alpha| = %.2f°, RMS = %.2f°', e_max, e_rms));
ylim([-1,1])
xlim([t_ss t(end)]);
xlabel("Time since balance control enabled (s)");
exportgraphics(gcf, 'figs/pid_results.png', 'Resolution', 300);
