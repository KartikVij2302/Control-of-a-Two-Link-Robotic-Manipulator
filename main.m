clc,clearvars,close;

time_frame = 0:0.01:10; x0 = [0.1,0.1,0,0,0,0];


%PID Control
[~,q] = ode45(@(t,x) ode_func_pid(t,x),time_frame,x0);

figure(1);
sgtitle("PID Control");

subplot(2,1,1);
plot(time_frame, q(:,1));
hold on;
plot(time_frame, zeros(1, numel(time_frame)), '--');
title("q1 vs t");
ylabel("q1");
xlabel("t");

subplot(2,1,2);
plot(time_frame, q(:,2));
hold on;
plot(time_frame, zeros(1, numel(time_frame)), '--');
title("q2 vs t");
ylabel("q2");
xlabel("t");

%PD Control
[~,q] = ode45(@(t,x) ode_func_pd(t,x),time_frame,x0);

figure(2);
sgtitle("PD Control");

subplot(2,1,1);
plot(time_frame, q(:,1));
hold on;
plot(time_frame, zeros(1, numel(time_frame)), '--');
title("q1 vs t");
ylabel("q1");
xlabel("t");
ylim([-0.5 0.5]);

subplot(2,1,2);
plot(time_frame, q(:,2));
hold on;
plot(time_frame, zeros(1, numel(time_frame)), '--');
title("q2 vs t");
ylabel("q2");
xlabel("t");
ylim([-0.5 0.5]);


%PI Control
[~,q] = ode45(@(t,x) ode_func_pi(t,x),time_frame,x0);

figure(3);
sgtitle("PI Control");

subplot(2,1,1);
plot(time_frame, q(:,1));
hold on;
plot(time_frame, zeros(1, numel(time_frame)), '--');
title("q1 vs t");
ylabel("q1");
xlabel("t");

subplot(2,1,2);
plot(time_frame, q(:,2));
hold on;
plot(time_frame, zeros(1, numel(time_frame)), '--');
title("q2 vs t");
ylabel("q2");
xlabel("t");