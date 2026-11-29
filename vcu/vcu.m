%% vcu.m
% Vehicle Control Unit for an IPMSM-based Electric Vehicle
% Inputs  : Accelerator pedal angle, motor speed and DC voltage
% Outputs : Reference d-axis and q-axis currents (id*, iq*)
%
% The VCU calculates the required motor torque and corresponding
% current references using MTPA and Field Weakening techniques.

clear;
clc;
close all;

%% 1. Vehicle Inputs

theta = 20;       % Accelerator pedal angle (degrees)
wm = 70;          % Motor speed (rad/s)
Vdc = 48;         % DC link voltage (V)

%% 2. Motor and Controller Parameters

P.p = 4;                  % Number of pole pairs
P.Ld = 0.35e-3;            % d-axis inductance (H)
P.Lq = 0.75e-3;            % q-axis inductance (H)
P.lam = 0.018;             % Permanent magnet flux linkage (Wb)

P.Imax = 40;               % Maximum allowable current (A)

% Voltage limit: Vmax = k_v * k_mod * Vdc
% The Simulink inverter uses SPWM, so the linear limit is Vdc/2 (k_mod = 0.5).
% k_v = 0.95 leaves 5 % headroom for the Rs*i drop and the PI controllers.
% (The stand-alone program in the thesis assumed SVPWM: k_mod = 1/sqrt(3), k_v = 1,
%  giving Vmax = 27.7 V and a base speed of 241.9 rad/s.)
P.k_mod = 0.5;             % Inverter voltage utilisation factor (SPWM)
P.k_v   = 0.95;            % Voltage headroom factor

% Accelerator pedal settings
P.theta_rel = 0;           % Pedal angle at released position
P.theta_full = 30;         % Pedal angle at fully pressed position
P.u_db = 0.04;             % Dead band (4%)
P.gamma = 1.6;             % Pedal response shaping factor

%% 3. Calculate Torque and Current References

% Convert pedal input into a torque request
[Te, u, Tmax] = pedal_to_torque(theta, wm, Vdc, P);

% Calculate the corresponding d-axis and q-axis currents
[id, iq] = torque_to_dq(Te, wm, Vdc, P);

% Calculate base speed and maximum operating speed
[~, wbase, wmax] = torque_limit(0, Vdc, P);

% Check the voltage required by the motor
Vmax = P.k_v * P.k_mod * Vdc;
Vrequired = P.p * wm * hypot(P.Ld*id + P.lam, P.Lq*iq);

% Identify the operating region
if Vrequired >= Vmax - 1e-6
    region = 'Field Weakening';
else
    region = 'MTPA';
end

%% 4. Display VCU Results

fprintf('\n============= VCU OUTPUT =============\n');

fprintf('Pedal Position       : %.2f degrees\n', theta);
fprintf('Normalised Pedal     : %.3f\n', u);

fprintf('Motor Speed          : %.1f rad/s\n', wm);
fprintf('Motor Speed          : %.0f RPM\n', wm*60/(2*pi));

fprintf('Available Torque     : %.3f Nm\n', Tmax);
fprintf('Requested Torque     : %.3f Nm\n', Te);

fprintf('Operating Region     : %s\n', region);

fprintf('Reference Id         : %.3f A\n', id);
fprintf('Reference Iq         : %.3f A\n', iq);

fprintf('Current Magnitude    : %.2f A\n', hypot(id,iq));
fprintf('Maximum Current      : %.2f A\n', P.Imax);

fprintf('Required Voltage     : %.2f V\n', Vrequired);
fprintf('Maximum Voltage      : %.2f V\n', Vmax);

fprintf('Base Speed           : %.1f rad/s\n', wbase);
fprintf('Maximum Speed        : %.1f rad/s\n', wmax);

fprintf('======================================\n\n');

%% 5. Generate a Table for Different Pedal Positions and Speeds

pedal_angles = 0:5:30;
motor_speeds = [0 100 round(wbase*10)/10 400 600 800 1200];   % includes the base speed

fprintf('%10s %10s %10s %10s %10s\n', ...
    'Pedal', 'Speed', 'Torque', 'Id', 'Iq');

for speed = motor_speeds

    for angle = pedal_angles

        torque = pedal_to_torque(angle, speed, Vdc, P);

        [id_ref, iq_ref] = torque_to_dq(torque, speed, Vdc, P);

        fprintf('%10.1f %10.1f %10.3f %10.2f %10.2f\n', ...
            angle, speed, torque, id_ref, iq_ref);

    end
end

%% 6. Plot the Torque-Speed and Power-Speed Characteristics

speed_range = linspace(0, 1.05*wmax, 300);   % up to just past the maximum speed

torque_max = arrayfun(@(speed) ...
    torque_limit(speed, Vdc, P), speed_range);

figure('Name', 'Motor Torque and Power Characteristics');

subplot(2,1,1);

plot(speed_range, torque_max, 'LineWidth', 1.5);
hold on;
grid on;

plot(wm, Te, 'ro', 'MarkerFaceColor', 'r');

ylabel('Torque (Nm)');
xlabel('Motor Speed (rad/s)');

legend('Maximum Torque', 'Present Torque Request');

title('Motor Torque-Speed Characteristics');

subplot(2,1,2);

plot(speed_range, torque_max .* speed_range, 'LineWidth', 1.5);
grid on;

xlabel('Motor Speed (rad/s)');
ylabel('Mechanical Power (W)');

title('Motor Power-Speed Characteristics');

%% 7. Plot Current Limit, MTPA Curve and Voltage Limit

figure('Name', 'Current Operating Point');

hold on;
grid on;
axis equal;

angle = linspace(0, pi, 300);

% Maximum current circle
plot(P.Imax*cos(angle), P.Imax*sin(angle), ...
    'k', 'LineWidth', 1.2);

% MTPA trajectory
k = P.lam / (2*(P.Lq - P.Ld));

iq_values = linspace(0, P.Imax, 200);

id_values = k - sqrt(k^2 + iq_values.^2);

plot(id_values, iq_values, 'b', 'LineWidth', 1.5);

% Voltage limit ellipse at the present motor speed
R = Vmax / (P.p * max(wm,1));

id_ellipse = -P.lam/P.Ld + (R/P.Ld)*cos(angle);
iq_ellipse = (R/P.Lq)*sin(angle);

plot(id_ellipse, iq_ellipse, ...
    'Color', [0.5 0.5 0.5], 'LineWidth', 1.2);

% Actual operating point calculated by the VCU
plot(id, iq, 'ro', ...
    'MarkerFaceColor', 'r', 'MarkerSize', 8);

xlabel('d-axis Current (A)');
ylabel('q-axis Current (A)');

xlim([-45 5]);
ylim([0 45]);

legend('Current Limit', 'MTPA Curve', ...
    'Voltage Limit', 'VCU Operating Point', ...
    'Location', 'northwest');

title(sprintf('Current References: Id = %.2f A, Iq = %.2f A', id, iq));


%% ================= LOCAL FUNCTIONS =================

function [torque, u, Tmax] = pedal_to_torque(theta, wm, Vdc, P)

    % Convert pedal angle into a normalised value between 0 and 1
    u = (theta - P.theta_rel) / (P.theta_full - P.theta_rel);

    u = min(max(u, 0), 1);

    % Find the maximum available torque at the current speed
    Tmax = torque_limit(wm, Vdc, P);

    % Apply the pedal dead band and response curve
    if u > P.u_db

        torque = ((u - P.u_db)/(1 - P.u_db))^P.gamma * Tmax;

    else

        torque = 0;

    end

end


function [id, iq] = torque_to_dq(Te, wm, Vdc, P)

    % Convert the torque request into d-axis and q-axis currents

    Vmax = P.k_v * P.k_mod * Vdc;

    wm = abs(wm);
    we = P.p * wm;

    torque = min(abs(Te), torque_limit(wm, Vdc, P));

    % Handle positive and negative torque requests
    direction = 1;

    if Te < 0
        direction = -1;
    end

    % First calculate the MTPA operating point
    [id, iq] = mtpa_from_torque(torque, P);

    % Check whether the required voltage exceeds the inverter limit
    if we * hypot(P.Ld*id + P.lam, P.Lq*iq) > Vmax

        % If voltage limit is exceeded, move to the voltage ellipse
        R = Vmax / we;

        id_right = (R - P.lam) / P.Ld;

        [id_left, ~, valid] = circle_ellipse(wm, Vmax, P);

        if ~valid
            id = -P.Imax;
            iq = 0;
            return;
        end

        % Use bisection to find the required current operating point
        low = id_left;
        high = id_right;

        for n = 1:60

            id = (low + high) / 2;

            iq = sqrt(max(R^2 - (P.Ld*id + P.lam)^2, 0)) / P.Lq;

            if torque_dq(id, iq, P) < torque
                high = id;
            else
                low = id;
            end

        end

        id = (low + high) / 2;

        iq = sqrt(max(R^2 - (P.Ld*id + P.lam)^2, 0)) / P.Lq;

    end

    iq = direction * iq;

end


function [Tmax, wbase, wmax] = torque_limit(wm, Vdc, P)

    % Calculate the maximum torque available at a given motor speed

    Vmax = P.k_v * P.k_mod * Vdc;
    wm = abs(wm);

    % Maximum torque operating point on the MTPA curve
    [id_A, iq_A] = mtpa_at_current(P.Imax, P);

    Tmax_A = torque_dq(id_A, iq_A, P);

    % Calculate base speed
    wbase = Vmax / (P.p * ...
        hypot(P.Ld*id_A + P.lam, P.Lq*iq_A));

    % Calculate theoretical maximum speed
    wmax = Vmax / (P.p * (P.lam - P.Ld*P.Imax));

    if wm <= wbase

        Tmax = Tmax_A;
        return;

    end

    % Above base speed, find the intersection of current and voltage limits
    [id, iq, valid] = circle_ellipse(wm, Vmax, P);

    if valid

        Tmax = torque_dq(id, iq, P);

    else

        Tmax = 0;

    end

end


function [id, iq, valid] = circle_ellipse(wm, Vmax, P)

    % Find the intersection of the current limit circle and voltage ellipse
    %
    % Current limit:
    % id^2 + iq^2 = Imax^2
    %
    % Voltage limit:
    % (Ld*id + lambda)^2 + (Lq*iq)^2 = (Vmax/we)^2

    R = Vmax / (P.p * wm);

    A = P.Ld^2 - P.Lq^2;
    B = 2 * P.Ld * P.lam;
    C = P.lam^2 + P.Lq^2*P.Imax^2 - R^2;

    D = B^2 - 4*A*C;

    id = -P.Imax;
    iq = 0;
    valid = false;

    best_torque = -inf;

    if D < 0
        return;
    end

    % Check both possible solutions
    for s = [1 -1]

        id_temp = (-B + s*sqrt(D)) / (2*A);

        iq_squared = P.Imax^2 - id_temp^2;

        if id_temp <= 0 && id_temp >= -P.Imax && iq_squared >= 0

            iq_temp = sqrt(iq_squared);

            torque = torque_dq(id_temp, iq_temp, P);

            if torque > best_torque

                best_torque = torque;

                id = id_temp;
                iq = iq_temp;

                valid = true;

            end

        end

    end

end


function [id, iq] = mtpa_from_torque(T, P)

    % Find the MTPA current references for the requested torque

    k = P.lam / (2*(P.Lq - P.Ld));

    low = 0;
    high = 2*P.Imax;

    % Use bisection to find the required q-axis current
    for n = 1:60

        iq = (low + high) / 2;

        id = k - sqrt(k^2 + iq^2);

        torque = torque_dq(id, iq, P);

        if torque < T
            low = iq;
        else
            high = iq;
        end

    end

    iq = (low + high) / 2;

    id = k - sqrt(k^2 + iq^2);

end


function [id, iq] = mtpa_at_current(Is, P)

    % Calculate the MTPA operating point for a given current magnitude

    delta_L = P.Lq - P.Ld;

    if Is < 1e-9

        id = 0;
        iq = 0;

        return;

    end

    c = (P.lam - sqrt(P.lam^2 + 8*delta_L^2*Is^2)) ...
        / (4*delta_L*Is);

    id = Is * c;

    iq = Is * sqrt(1 - c^2);

end


function torque = torque_dq(id, iq, P)

    % Calculate electromagnetic torque of the IPMSM

    torque = 1.5 * P.p * ...
        (P.lam*iq + (P.Ld - P.Lq)*id*iq);

end
