%% h7_supervisor_init_bus.m
% Creates Simulink.Bus definitions (H7_Supervisor_In_Bus, H7_Supervisor_Out_Bus)
% and ICD v5.0 constants matching firmware/stm32h7_supervisor/Core/Inc/h7_supervisor_sf.h
% 1:1 for MATLAB/Stateflow modeling and Embedded Coder code generation.
%
% Author : Team ConFiG
% Date   : 2026-12-18
% License: GPL-2.0-or-later

clear H7_Supervisor_In_Bus H7_Supervisor_Out_Bus

%% Frozen ICD v5.0 constants (aligned with firmware/common/rover_protocol.h)
H7_STEP_TS                 = 0.020;  % 20 ms supervisory period [s]
H7_V_MAX_NOM_MMS           = int16(500);
H7_W_MAX_NOM_MRADS         = int16(3000);
H7_JOY_DEADZONE            = int16(50);
H7_CONSENSUS_V_TOL_MMS     = int16(50);
H7_CONSENSUS_W_TOL_MRADS   = int16(200);
H7_CONSENSUS_MAX_DISAGREE  = uint8(10);

H7_SONAR_EMERG_CM          = uint16(70);
H7_SONAR_HARD_STOP_CM      = uint16(75);
H7_SONAR_SIDE_FREE_CM      = uint16(100);
H7_SONAR_STATIC_BRAKE_CM   = uint16(150);
H7_SONAR_START_RELEASE_CM  = uint16(160);
H7_SONAR_MOV_MAX_CM        = uint16(300);
H7_MOV_OBS_MIN_MS          = uint32(180);
H7_MOV_OBS_MAX_MS          = uint32(3000);
H7_TOF_OBS_CM              = uint8(15);
H7_TOF_START_INHIBIT_CM    = uint8(25);
H7_PITCH_LIMIT_CDEG        = int16(2000);
H7_IMU_MISMATCH_CDEG       = int16(1000);

%% Helper to build Simulink.BusElement concisely
makeElem = @(name, dtype) local_elem(name, dtype);

%% Input Bus: H7_Supervisor_In_t
inElems = [
    makeElem('now_ms',             'uint32')
    makeElem('joy_fresh',          'uint8')
    makeElem('joy_valid',          'uint8')
    makeElem('joy_x',              'int16')
    makeElem('joy_y',              'int16')
    makeElem('btn_estop',          'uint8')
    makeElem('btn_rearm',          'uint8')
    makeElem('g4_cons_fresh',      'uint8')
    makeElem('g4_sys_mode',        'uint8')
    makeElem('g4_derating_lvl',    'uint8')
    makeElem('g4_maneuver_cmd',    'uint8')
    makeElem('g4_v_prop',          'int16')
    makeElem('g4_w_prop',          'int16')
    makeElem('g4_estop_active',    'uint8')
    makeElem('g4_estop_reason',    'uint8')
    makeElem('g4_estop_hard_lock', 'uint8')
    makeElem('g4_diag_fresh',      'uint8')
    makeElem('g4_thermal_state',   'uint8')
    makeElem('sonars_fresh',       'uint8')
    makeElem('sonar_left_cm',      'uint16')
    makeElem('sonar_front_cm',     'uint16')
    makeElem('sonar_right_cm',     'uint16')
    makeElem('sonar_left_valid',   'uint8')
    makeElem('sonar_front_valid',  'uint8')
    makeElem('sonar_right_valid',  'uint8')
    makeElem('g0_odom_fresh',      'uint8')
    makeElem('v_l_meas',           'int16')
    makeElem('v_r_meas',           'int16')
    makeElem('mot_l_fault',        'uint8')
    makeElem('mot_r_fault',        'uint8')
    makeElem('enc_l_fault',        'uint8')
    makeElem('enc_r_fault',        'uint8')
    makeElem('g0_imu_fault',       'uint8')
    makeElem('motor_stall',        'uint8')
    makeElem('g0_imu_fresh',       'uint8')
    makeElem('pitch_g0_cdeg',      'int16')
    makeElem('h7_imu_ok',          'uint8')
    makeElem('pitch_h7_cdeg',      'int16')
    makeElem('h7_mag_ok',          'uint8')
    makeElem('tof_ok',             'uint8')
    makeElem('tof_front_cm',       'uint8')
    makeElem('tof_cliff',          'uint8')
    makeElem('tof_obs_15cm',       'uint8')
    makeElem('h7_vbat_low',        'uint8')
    makeElem('h7_vbat_crit',       'uint8')
];

H7_Supervisor_In_Bus = Simulink.Bus;
H7_Supervisor_In_Bus.Description = 'H7_Supervisor_In_t (ICD v5.0)';
H7_Supervisor_In_Bus.HeaderFile  = 'h7_supervisor_sf.h';
H7_Supervisor_In_Bus.Elements    = inElems;

%% Output Bus: H7_Supervisor_Out_t
outElems = [
    makeElem('sys_mode',           'uint8')
    makeElem('derating_lvl',       'uint8')
    makeElem('maneuver_cmd',       'uint8')
    makeElem('v_ref',              'int16')
    makeElem('w_ref',              'int16')
    makeElem('enable_motors',      'uint8')
    makeElem('smooth_brake',       'uint8')
    makeElem('fault_mask',         'uint8')
    makeElem('emit_estop',         'uint8')
    makeElem('stop_reason',        'uint8')
    makeElem('hard_lock',          'uint8')
    makeElem('partner_isolated',   'uint8')
    makeElem('consensus_disagree', 'uint8')
    makeElem('mode_changed',       'uint8')
];

H7_Supervisor_Out_Bus = Simulink.Bus;
H7_Supervisor_Out_Bus.Description = 'H7_Supervisor_Out_t (ICD v5.0)';
H7_Supervisor_Out_Bus.HeaderFile  = 'h7_supervisor_sf.h';
H7_Supervisor_Out_Bus.Elements    = outElems;

fprintf('[H7] Simulink.Bus objects created: H7_Supervisor_In_Bus (%d elems), H7_Supervisor_Out_Bus (%d elems)\n', ...
        numel(inElems), numel(outElems));

function e = local_elem(name, dtype)
    e = Simulink.BusElement;
    e.Name     = name;
    e.DataType = dtype;
    e.Dimensions = 1;
    e.Complexity = 'real';
end
