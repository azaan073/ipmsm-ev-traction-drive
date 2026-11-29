%% init_params.m
% Run this before simulating model/MCU_VCU.slx.
%
% The model reads one variable from the MATLAB workspace: "pedal", the
% accelerator-pedal profile used by the From Workspace block.
% Format: pedal = [time (s), pedal angle (deg); ...]
% Interpolation is ON in the block, so the angle ramps between points.
% All other parameters are entered directly in the model blocks and are
% listed at the end of this file for reference.

%% Choose a pedal profile
profile = 'quick';     % 'quick' (5 s check) or 'full' (24 s drive cycle)

% Quick check, 5 s: MTPA at part load, then the start of field weakening
pedal_quick = [ 0.0   0
                0.5   0
                0.5   6
                2.5   6
                3.0  12
                4.0  12
                4.5  20
                5.0  20 ];

% Full drive cycle, 24 s (results in the README):
% 0 -> 6 -> 12 -> 20 -> 25 -> 30 deg, then pedal released (coasting)
pedal_full  = [ 0.0   0
                0.5   0
                0.5   6
                2.5   6
                3.0  12
                4.0  12
                4.5  20
                6.5  20
                7.0  25
                9.0  25
                9.5  30
               17.0  30
               18.0   0
               24.0   0 ];

switch profile
    case 'quick'
        pedal  = pedal_quick;
    case 'full'
        pedal  = pedal_full;
    otherwise
        error('profile must be ''quick'' or ''full''.');
end
t_stop = pedal(end, 1);

% Set the model's stop time to match the profile (if the model is open)
if bdIsLoaded('MCU_VCU')
    set_param('MCU_VCU', 'StopTime', num2str(t_stop));
end

fprintf('Pedal profile: %s (%g s). Set the stop time to %g s if the model is not open.\n', ...
        profile, t_stop, t_stop);
if strcmp(profile, 'full')
    fprintf('Note: the full 24 s cycle takes about 1-1.5 hours to simulate.\n');
end

%% Reference: values entered in the model blocks (not used by this script)
%
% DC link ......................... 48 V (Constant block and DC source)
% Inverter ........................ 6 MOSFETs, SPWM, 20 kHz sawtooth carrier
% PMSM block ...................... p = 4, lambda = 0.018 Wb,
%                                   Ld = 0.35 mH, Lq = 0.75 mH, L0 = 0.16 mH,
%                                   Rs = 0.015 ohm, rotor inertia 0.001 kg*m^2
% Load ............................ inertia 0.005 kg*m^2, damper 0.0005 N*m*s/rad
% d-axis PI ....................... Kp = 2.2,  Ki = 94.25, Ts = 50 us, limits +/-24 V
% q-axis PI ....................... Kp = 4.71, Ki = 94.25, Ts = 50 us, limits +/-24 V
% VCU (MATLAB Function block) ..... Imax = 40 A, Vmax = 0.95*Vdc/2 = 22.8 V,
%                                   pedal 0-30 deg, dead band 4 %, gamma = 1.6
% Solver .......................... ode23t, Accelerator mode
