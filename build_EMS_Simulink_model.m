function mdl = build_EMS_Simulink_model(open_after)
% BUILD_EMS_SIMULINK_MODEL  Creates EMS_Microgrid_System.slx from scratch,
% laid out like the reference microgrid model:
%
%   Utility_Point_of_Connection (33 kV source) -> Step_Down_Transformer
%   (33 kV / 415 V, Yg-Yg) -> Substation_Breaker (normally closed) ->
%   POC_Measurement -> 415 V, 50 Hz bus with
%       Variable_Load            (variable load from pvLoadPriceData.mat)
%       Load                     (constant 350 kW)
%       Solar_Array              (irradiance from pvLoadPriceData.mat)
%       Energy_Storage_System    (battery + inverter)
%   Energy_Management_System     (the MILP, once per hour)  -> Pcmd -> ESS
%   Microgrid_Measurements       (grid power, voltage, SOC, price, costs, logging)
%   Irradiance_Profiles, Time_and_Data (signal sources), powergui (Phasor, 50 Hz)
%
% Signals travel between blocks with Goto/From tags (like [islandCmd],
% [battM], [pvM] in the reference model); only the three-phase power lines
% are drawn as wires.
%
%   build_EMS_Simulink_model        - build, save and open
%   build_EMS_Simulink_model(false) - build and save only
%
% ROBUSTNESS: this script cannot know your exact release. Every parameter
% is set by its internal name first and, if that fails, by its dialog
% prompt text; anything that still cannot be set is collected and printed
% at the end as a short to-do list instead of aborting the build. If the
% Specialized Power Systems library is not available (it is removed from
% R2026a), the electrical network is skipped and the rest of the model
% (EMS, energy model, accounting) is still built and runs.

    if nargin < 1, open_after = true; end
    mdl  = 'EMS_Microgrid_System';
    here = fileparts(mfilename('fullpath'));

    evalin('base', 'init_EMS_Simulink;');     % every block parameter below refers to these
    setappdata(0, 'EMS_build_issues', {});
    nextpos([], 'RESET');
    has_sps = sps_available();
    if ~has_sps
        issue(['Specialized Power Systems (powerlib) is not available in this MATLAB release: ' ...
               'the electrical network (source, transformer, breaker, loads) was NOT built. ' ...
               'EMS, energy model and accounting were built and will run.']);
    end

    if bdIsLoaded(mdl), close_system(mdl, 0); end
    mfile = fullfile(here, [mdl, '.slx']);
    if exist(mfile, 'file'), delete(mfile); end
    new_system(mdl);
    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23tb', ...
        'MaxStep', 'Ts_hour/6', 'StartTime', '0', 'StopTime', 'Nsim*Ts_hour-1', ...
        'ReturnWorkspaceOutputs', 'on', ...
        'PreLoadFcn', 'init_EMS_Simulink;', 'InitFcn', 'init_EMS_Simulink;');

    %% ================= explicit signal-only blocks =================
    sub(mdl, 'Time_and_Data',            [60 330 230 390],  'cyan');
    build_time_data([mdl, '/Time_and_Data']);
    sub(mdl, 'Irradiance_Profiles',      [1180 470 1330 530], 'yellow');
    build_irradiance([mdl, '/Irradiance_Profiles']);
    sub(mdl, 'Energy_Management_System', [1380 880 1560 960], 'orange');
    build_ems([mdl, '/Energy_Management_System']);
    sub(mdl, 'Microgrid_Measurements',   [60 560 400 760],  'lightBlue');
    build_measurements([mdl, '/Microgrid_Measurements']);

    %% ================= top-level switches =================
    add(mdl, 'Constant', 'Breaker_Command', 'Value', 'Breaker_closed');
    tagout(mdl, 'Breaker_tag', 'gridCmd');
    sig(mdl, 'Breaker_Command/1', 'Breaker_tag/1');
    add(mdl, 'Constant', 'EMS_ON_OFF', 'Value', 'EMS_enable');
    tagout(mdl, 'EMS_tag', 'EMSenable');
    sig(mdl, 'EMS_ON_OFF/1', 'EMS_tag/1');

    %% ================= substation and measurement point =================
    % The voltage / current phasors of the measurement point are published as
    % tags [Vabc] and [Iabc] (zeros if no electrical network is available).
    tagout(mdl, 'POC_tag_V', 'Vabc');
    tagout(mdl, 'POC_tag_I', 'Iabc');
    if has_sps
        gui = [mdl, '/powergui'];
        try
            add_block('powerlib/powergui', gui, 'Position', [60 230 160 280]);
            setp(gui, 'SimulationMode', 'Phasor');
            setp(gui, 'frequency', num2str(evalin('base', 'f_sys')));
        catch
            issue('Could not add the powergui block - add one manually (Simulation mode: Phasor, 50 Hz).');
        end

        addsps(mdl, 'Utility_Point_of_Connection', 'Source3ph');
        addsps(mdl, 'Step_Down_Transformer', 'Trafo3ph');
        addsps(mdl, 'Substation_Breaker', 'Breaker3ph');
        addsps(mdl, 'POC_Measurement', 'VI3ph');

        src = [mdl, '/Utility_Point_of_Connection'];
        setp(src, 'Voltage', 'V_grid_LL', 'phase-to-phase rms voltage');
        setp(src, 'Frequency', 'f_sys', 'Frequency');
        setp(src, 'PhaseAngle', '0', 'Phase angle');
        setp(src, 'SpecifyImpedance', 'on', 'Specify impedance using short-circuit level');
        setp(src, 'ShortCircuitLevel', 'Ssc_grid', 'short-circuit level at base voltage');
        setp(src, 'BaseVoltage', 'V_grid_LL', 'Base voltage');
        setp(src, 'XRratio', 'XR_grid', 'X/R ratio');

        tr = [mdl, '/Step_Down_Transformer'];
        setp(tr, 'NominalPower', '[S_trafo f_sys]', 'Nominal power');
        setp(tr, 'Winding1Connection', 'Yg', 'Winding 1 connection');
        setp(tr, 'Winding1', '[V_grid_LL trafo_R_pu/2 trafo_X_pu/2]', 'Winding 1 parameters');
        setp(tr, 'Winding2Connection', 'Yg', 'Winding 2 connection');
        setp(tr, 'Winding2', '[V_bus_LL trafo_R_pu/2 trafo_X_pu/2]', 'Winding 2 parameters');
        setp(tr, 'Rm', '500', 'Magnetization resistance');
        setp(tr, 'Lm', '500', 'Magnetization inductance');

        br = [mdl, '/Substation_Breaker'];
        setp(br, 'External', 'on', 'External control of switching times');
        % setp(br, 'InitialState', '1', 'Initial state');
        setp(br, 'InitialStatus', 'closed', 'Initial status'); % Updated parameter name and value

        vi = [mdl, '/POC_Measurement'];
        setp(vi, 'VoltageMeasurement', 'phase-to-ground', 'Voltage measurement');
        setp(vi, 'CurrentMeasurement', 'yes', 'Current measurement');

        tagin(mdl, 'Breaker_cmd_in', 'gridCmd');
        sigsps(mdl, 'Breaker_cmd_in/1', 'Substation_Breaker/1');
        sigsps(mdl, 'POC_Measurement/1', 'POC_tag_V/1');
        sigsps(mdl, 'POC_Measurement/2', 'POC_tag_I/1');

        phys3(mdl, 'Utility_Point_of_Connection', 'RConn', 'Step_Down_Transformer', 'LConn');
        phys3(mdl, 'Step_Down_Transformer', 'RConn', 'Substation_Breaker', 'LConn');
        phys3(mdl, 'Substation_Breaker', 'RConn', 'POC_Measurement', 'LConn');
    else
        add(mdl, 'Constant', 'POC_V0', 'Value', '[0;0;0]');
        add(mdl, 'Constant', 'POC_I0', 'Value', '[0;0;0]');
        sig(mdl, 'POC_V0/1', 'POC_tag_V/1');
        sig(mdl, 'POC_I0/1', 'POC_tag_I/1');
    end

    %% ================= device: Load (constant 350 kW) =================
    add(mdl, 'Constant', 'CL_kW', 'Value', 'Pload_const');
    tagout(mdl, 'CL_tag', 'Pconst');
    sig(mdl, 'CL_kW/1', 'CL_tag/1');
    if has_sps
        addsps(mdl, 'CL_Load', 'RLCLoad3ph');
        cl = [mdl, '/CL_Load'];
        % setp(cl, 'NominalVoltage', '[V_bus_LL f_sys]', 'Nominal phase-to-phase voltage');
        setp(cl, 'NominalVoltage', '[V_bus_LL]', 'Nominal phase-to-phase voltage'); %Changed to scalar V_bus_LL
        setp(cl, 'ActivePower', 'Pload_const*1000', 'Active power');
        % setp(cl, 'InductivePower', 'Pload_const*1000*tan(acos(PF_site))', 'Inductive reactive power');
        setp(cl, 'InductivePower', '0', 'Inductive reactive power');   % <--- Set to 0 (purely resistive)
        setp(cl, 'CapacitivePower', '0', 'Capacitive reactive power');
    end

    %% ================= device: Variable Load =================
    tagin(mdl, 'VL_in', 'loadFluc');
    if has_sps
        add(mdl, 'Gain', 'VL_kW2W', 'Gain', '1000');
        add(mdl, 'Gain', 'VL_kvar', 'Gain', '1000*tan(acos(PF_site))');
        add(mdl, 'Mux', 'VL_PQ', 'Inputs', '2');
        addsps(mdl, 'VL_Load', 'DynLoad3ph');
        setp([mdl, '/VL_Load'], 'NominalVoltage', '[V_bus_LL f_sys]', 'Nominal L-L voltage');
        setp([mdl, '/VL_Load'], 'ExternalControl', 'on', 'External control of PQ');
        sig(mdl, 'VL_in/1', 'VL_kW2W/1');
        sig(mdl, 'VL_in/1', 'VL_kvar/1');
        sig(mdl, 'VL_kW2W/1', 'VL_PQ/1');
        sig(mdl, 'VL_kvar/1', 'VL_PQ/2');
        sigsps(mdl, 'VL_PQ/1', 'VL_Load/1');
    else
        add(mdl, 'Terminator', 'VL_term');
        sig(mdl, 'VL_in/1', 'VL_term/1');
    end

    %% ================= device: Solar Array (PV, curtailment, inverter interface) =================
    tagin(mdl, 'PV_avail', 'PpvAvail');
    tagin(mdl, 'PV_pc', 'Pconst');
    tagin(mdl, 'PV_pv', 'loadFluc');
    tagin(mdl, 'PV_pb', 'Pbatt');
    add(mdl, 'Sum', 'PV_Pload', 'Inputs', '++');
    add(mdl, 'MF:blk_PV_Curtailment.m', 'PV_Curtail');
    add(mdl, 'Mux', 'PV_M', 'Inputs', '3');
    tagout(mdl, 'PV_tag_M', 'pvM');
    sig(mdl, 'PV_pc/1', 'PV_Pload/1');
    sig(mdl, 'PV_pv/1', 'PV_Pload/2');
    sig(mdl, 'PV_avail/1', 'PV_Curtail/1');
    sig(mdl, 'PV_Pload/1', 'PV_Curtail/2');
    sig(mdl, 'PV_pb/1', 'PV_Curtail/3');
    sig(mdl, 'PV_avail/1', 'PV_M/1');
    sig(mdl, 'PV_Curtail/1', 'PV_M/2');
    sig(mdl, 'PV_Curtail/2', 'PV_M/3');
    sig(mdl, 'PV_M/1', 'PV_tag_M/1');
    if has_sps
        add(mdl, 'Gain', 'PV_P_W', 'Gain', '-1000');
        add(mdl, 'Constant', 'PV_Q0', 'Value', '0');
        add(mdl, 'Mux', 'PV_PQ', 'Inputs', '2');
        addsps(mdl, 'PV_Load', 'DynLoad3ph');
        setp([mdl, '/PV_Load'], 'NominalVoltage', '[V_bus_LL f_sys]', 'Nominal L-L voltage');
        setp([mdl, '/PV_Load'], 'ExternalControl', 'on', 'External control of PQ');
        sig(mdl, 'PV_Curtail/1', 'PV_P_W/1');
        sig(mdl, 'PV_P_W/1', 'PV_PQ/1');
        sig(mdl, 'PV_Q0/1', 'PV_PQ/2');
        sigsps(mdl, 'PV_PQ/1', 'PV_Load/1');
    else
        add(mdl, 'Terminator', 'PV_term');
        sig(mdl, 'PV_Curtail/1', 'PV_term/1');
    end

    %% ================= device: Energy Storage System (battery + inverter) =================
    tagin(mdl, 'ES_cmd', 'Pcmd');
    add(mdl, 'Saturation', 'ES_Dis_Limit', 'UpperLimit', 'Pdis_max', 'LowerLimit', '0');
    add(mdl, 'Gain', 'ES_Neg', 'Gain', '-1');
    add(mdl, 'Saturation', 'ES_Ch_Limit', 'UpperLimit', 'Pch_max', 'LowerLimit', '0');
    add(mdl, 'Gain', 'ES_ChEff', 'Gain', 'eta_ch*dt');
    add(mdl, 'Gain', 'ES_DisEff', 'Gain', 'dt/eta_dis');
    add(mdl, 'Sum', 'ES_Energy_Balance', 'Inputs', '++-');
    add(mdl, 'Saturation', 'ES_SOC_Limits', 'UpperLimit', 'Emax', 'LowerLimit', 'Emin');
    add(mdl, 'UnitDelay', 'ES_Energy_State', 'InitialCondition', 'E0_init', 'SampleTime', 'Ts_hour');
    add(mdl, 'Gain', 'ES_SOC_pct', 'Gain', '100/Ecap');
    add(mdl, 'Sum', 'ES_Pbatt', 'Inputs', '+-');
    tagout(mdl, 'ES_tag_Pbatt', 'Pbatt');
    add(mdl, 'Mux', 'ES_M', 'Inputs', '4');
    tagout(mdl, 'ES_tag_M', 'battM');
    tagin(mdl, 'ES_mode', 'gridCmd');
    add(mdl, 'Terminator', 'ES_mode_t');
    sig(mdl, 'ES_cmd/1', 'ES_Dis_Limit/1');
    sig(mdl, 'ES_cmd/1', 'ES_Neg/1');
    sig(mdl, 'ES_Neg/1', 'ES_Ch_Limit/1');
    sig(mdl, 'ES_Ch_Limit/1', 'ES_ChEff/1');
    sig(mdl, 'ES_Dis_Limit/1', 'ES_DisEff/1');
    sig(mdl, 'ES_Energy_State/1', 'ES_Energy_Balance/1');
    sig(mdl, 'ES_ChEff/1', 'ES_Energy_Balance/2');
    sig(mdl, 'ES_DisEff/1', 'ES_Energy_Balance/3');
    sig(mdl, 'ES_Energy_Balance/1', 'ES_SOC_Limits/1');
    sig(mdl, 'ES_SOC_Limits/1', 'ES_Energy_State/1');
    sig(mdl, 'ES_Energy_State/1', 'ES_SOC_pct/1');
    sig(mdl, 'ES_Dis_Limit/1', 'ES_Pbatt/1');
    sig(mdl, 'ES_Ch_Limit/1', 'ES_Pbatt/2');
    sig(mdl, 'ES_Pbatt/1', 'ES_tag_Pbatt/1');
    sig(mdl, 'ES_Energy_State/1', 'ES_M/1');
    sig(mdl, 'ES_SOC_pct/1', 'ES_M/2');
    sig(mdl, 'ES_Ch_Limit/1', 'ES_M/3');
    sig(mdl, 'ES_Dis_Limit/1', 'ES_M/4');
    sig(mdl, 'ES_M/1', 'ES_tag_M/1');
    sig(mdl, 'ES_mode/1', 'ES_mode_t/1');
    if has_sps
        add(mdl, 'Gain', 'ES_P_W', 'Gain', '-1000');
        add(mdl, 'Constant', 'ES_Qref', 'Value', 'Qref_kvar*1000');
        add(mdl, 'Mux', 'ES_PQ', 'Inputs', '2');
        addsps(mdl, 'ES_Load', 'DynLoad3ph');
        setp([mdl, '/ES_Load'], 'NominalVoltage', '[V_bus_LL f_sys]', 'Nominal L-L voltage');
        setp([mdl, '/ES_Load'], 'ExternalControl', 'on', 'External control of PQ');
        sig(mdl, 'ES_Pbatt/1', 'ES_P_W/1');
        sig(mdl, 'ES_P_W/1', 'ES_PQ/1');
        sig(mdl, 'ES_Qref/1', 'ES_PQ/2');
        sigsps(mdl, 'ES_PQ/1', 'ES_Load/1');
    end

    %% ================= connect the devices to the 415 V bus =================
    if has_sps
        phys3(mdl, 'POC_Measurement', 'RConn', 'CL_Load', 'LConn');
        phys3(mdl, 'POC_Measurement', 'RConn', 'VL_Load', 'LConn');
        phys3(mdl, 'POC_Measurement', 'RConn', 'PV_Load', 'LConn');
        phys3(mdl, 'POC_Measurement', 'RConn', 'ES_Load', 'LConn');
    end

    %% ================= wrap each device into ONE block (like the reference model) =================
    group_device(mdl, 'VL', 'Variable_Load',         [1180 40 1330 150],  'white');
    group_device(mdl, 'CL', 'Load',                  [1180 250 1330 330], 'gray');
    group_device(mdl, 'PV', 'Solar_Array',           [1180 560 1330 700], 'yellow');
    group_device(mdl, 'ES', 'Energy_Storage_System', [1180 820 1330 1000], 'cyan');

    %% ================= check, save, report =================
    try
        set_param(mdl, 'SimulationCommand', 'update');
    catch ME
        issue(['Model update (compile) reported: ', ME.message]);
    end
    % Make the model tidy
    try
        Simulink.BlockDiagram.arrangeSystem(mdl);
    catch
    end

    save_system(mdl, mfile);
    fprintf('Built and saved %s\n', mfile);

    L = getappdata(0, 'EMS_build_issues');
    if isempty(L)
        fprintf('Build finished with no issues.\n');
    else
        fprintf('\n%d item(s) need your attention:\n', numel(L));
        for i = 1:numel(L), fprintf('  %2d. %s\n', i, L{i}); end
        fprintf('(see README_Simulink.md, Troubleshooting)\n');
    end
    if open_after, open_system(mdl); end
end

%% =====================================================================
%% explicit signal-only sub-systems
%% =====================================================================
function build_time_data(sys)
    add(sys, 'DigitalClock', 'TD_Clock', 'SampleTime', 'Ts_hour');
    add(sys, 'MF:blk_Hour_Index.m', 'TD_Hour');
    tagout(sys, 'TD_tag_k', 'hourK');
    add(sys, 'Constant', 'TD_GTI', 'Value', 'GTI_all');
    add(sys, 'Constant', 'TD_Pvar', 'Value', 'Pvar_all');
    add(sys, 'Constant', 'TD_lambda', 'Value', 'lambda_all');
    add(sys, 'MF:blk_Data_Index.m', 'TD_Data');
    tagout(sys, 'TD_tag_GTI', 'GTI');
    tagout(sys, 'TD_tag_Pvar', 'loadFluc');
    tagout(sys, 'TD_tag_cost', 'costData');
    sig(sys, 'TD_Clock/1', 'TD_Hour/1');
    sig(sys, 'TD_Hour/1', 'TD_tag_k/1');
    sig(sys, 'TD_Hour/1', 'TD_Data/1');
    sig(sys, 'TD_GTI/1', 'TD_Data/2');
    sig(sys, 'TD_Pvar/1', 'TD_Data/3');
    sig(sys, 'TD_lambda/1', 'TD_Data/4');
    sig(sys, 'TD_Data/1', 'TD_tag_GTI/1');
    sig(sys, 'TD_Data/2', 'TD_tag_Pvar/1');
    sig(sys, 'TD_Data/3', 'TD_tag_cost/1');
end

function build_irradiance(sys)
    % irradiance (W/m^2) x rated kWp / 1000 = available PV power (kW)
    tagin(sys, 'IP_in', 'GTI');
    add(sys, 'Gain', 'IP_gain', 'Gain', 'Ppv_rated/1000');
    tagout(sys, 'IP_tag', 'PpvAvail');
    sig(sys, 'IP_in/1', 'IP_gain/1');
    sig(sys, 'IP_gain/1', 'IP_tag/1');
end

function build_ems(sys)
    % Once per hour: forecast windows + measured state -> MILP -> Pcmd
    tagin(sys, 'EM_k', 'hourK');
    tagin(sys, 'EM_batt', 'battM');
    add(sys, 'Demux', 'EM_demux', 'Outputs', '4');
    add(sys, 'Terminator', 'EM_t2');
    add(sys, 'Terminator', 'EM_t3');
    add(sys, 'Terminator', 'EM_t4');
    tagin(sys, 'EM_peak', 'Ppeak');
    tagin(sys, 'EM_en', 'EMSenable');
    add(sys, 'Constant', 'EM_c_pv', 'Value', 'Ppv_fc_all');
    add(sys, 'Constant', 'EM_c_load', 'Value', 'Pload_fc_all');
    add(sys, 'Constant', 'EM_c_lam', 'Value', 'lambda_all');
    add(sys, 'Constant', 'EM_c_cap', 'Value', 'Pcap_all');
    add(sys, 'Constant', 'EM_c_pvec', 'Value', 'pvec');
    add(sys, 'MF:blk_Forecast_Window.m', 'EM_Forecast');
    add(sys, 'MF:blk_MILP_Controller.m', 'EM_Controller');
    add(sys, 'Sum', 'EM_cmd', 'Inputs', '+-');
    tagout(sys, 'EM_tag_cmd', 'Pcmd');
    tagout(sys, 'EM_tag_ych', 'ych');
    tagout(sys, 'EM_tag_ydis', 'ydis');
    tagout(sys, 'EM_tag_ok', 'solveOK');

    sig(sys, 'EM_k/1', 'EM_Forecast/1');
    sig(sys, 'EM_c_pv/1', 'EM_Forecast/2');
    sig(sys, 'EM_c_load/1', 'EM_Forecast/3');
    sig(sys, 'EM_c_lam/1', 'EM_Forecast/4');
    sig(sys, 'EM_c_cap/1', 'EM_Forecast/5');
    sig(sys, 'EM_batt/1', 'EM_demux/1');
    sig(sys, 'EM_demux/2', 'EM_t2/1');
    sig(sys, 'EM_demux/3', 'EM_t3/1');
    sig(sys, 'EM_demux/4', 'EM_t4/1');
    sig(sys, 'EM_Forecast/1', 'EM_Controller/1');
    sig(sys, 'EM_Forecast/2', 'EM_Controller/2');
    sig(sys, 'EM_Forecast/3', 'EM_Controller/3');
    sig(sys, 'EM_Forecast/4', 'EM_Controller/4');
    sig(sys, 'EM_demux/1', 'EM_Controller/5');
    sig(sys, 'EM_peak/1', 'EM_Controller/6');
    sig(sys, 'EM_c_pvec/1', 'EM_Controller/7');
    sig(sys, 'EM_en/1', 'EM_Controller/8');
    sig(sys, 'EM_Controller/2', 'EM_cmd/1');
    sig(sys, 'EM_Controller/1', 'EM_cmd/2');
    sig(sys, 'EM_cmd/1', 'EM_tag_cmd/1');
    sig(sys, 'EM_Controller/3', 'EM_tag_ych/1');
    sig(sys, 'EM_Controller/4', 'EM_tag_ydis/1');
    sig(sys, 'EM_Controller/5', 'EM_tag_ok/1');
end

function build_measurements(sys)
    % Meter-side view: grid accounting (kW, kVA, running peak), economics,
    % POC electrical measurement, logging and scopes.
    tagin(sys, 'MM_pconst', 'Pconst');
    tagin(sys, 'MM_pvar', 'loadFluc');
    tagin(sys, 'MM_pbatt', 'Pbatt');
    tagin(sys, 'MM_cost', 'costData');
    tagin(sys, 'MM_V', 'Vabc');
    tagin(sys, 'MM_I', 'Iabc');
    tagin(sys, 'MM_batt', 'battM');
    tagin(sys, 'MM_pv', 'pvM');
    tagin(sys, 'MM_ych', 'ych');
    tagin(sys, 'MM_ydis', 'ydis');
    tagin(sys, 'MM_ok', 'solveOK');

    add(sys, 'Sum', 'MM_load', 'Inputs', '++');
    add(sys, 'Demux', 'MM_bdemux', 'Outputs', '4');
    add(sys, 'Demux', 'MM_pvdemux', 'Outputs', '3');
    sig(sys, 'MM_pconst/1', 'MM_load/1');
    sig(sys, 'MM_pvar/1', 'MM_load/2');
    sig(sys, 'MM_batt/1', 'MM_bdemux/1');
    sig(sys, 'MM_pv/1', 'MM_pvdemux/1');

    % ---- grid accounting: need = Pload - Ppv - Pbatt ; import = max(need,0) ; surplus = max(-need,0)
    add(sys, 'Sum', 'MM_need', 'Inputs', '+--');
    add(sys, 'Saturation', 'MM_grid', 'UpperLimit', 'inf', 'LowerLimit', '0');
    add(sys, 'Gain', 'MM_neg', 'Gain', '-1');
    add(sys, 'Saturation', 'MM_curt', 'UpperLimit', 'inf', 'LowerLimit', '0');
    add(sys, 'Gain', 'MM_kva', 'Gain', '1/PF_site');
    add(sys, 'MinMax', 'MM_peakmax', 'Function', 'max', 'Inputs', '2');
    add(sys, 'UnitDelay', 'MM_peakdly', 'InitialCondition', 'Ppeak_initial', 'SampleTime', 'Ts_hour');
    tagout(sys, 'MM_tag_peak', 'Ppeak');
    sig(sys, 'MM_load/1', 'MM_need/1');
    sig(sys, 'MM_pvdemux/1', 'MM_need/2');
    sig(sys, 'MM_pbatt/1', 'MM_need/3');
    sig(sys, 'MM_need/1', 'MM_grid/1');
    sig(sys, 'MM_need/1', 'MM_neg/1');
    sig(sys, 'MM_neg/1', 'MM_curt/1');
    sig(sys, 'MM_grid/1', 'MM_kva/1');
    sig(sys, 'MM_kva/1', 'MM_peakmax/1');
    sig(sys, 'MM_peakdly/1', 'MM_peakmax/2');
    sig(sys, 'MM_peakmax/1', 'MM_peakdly/1');
    sig(sys, 'MM_peakdly/1', 'MM_tag_peak/1');

    % ---- economics of the system (with or without EMS)
    add(sys, 'Product', 'MM_rate');
    add(sys, 'Gain', 'MM_hcost', 'Gain', 'dt');
    add(sys, 'Sum', 'MM_cumsum', 'Inputs', '++');
    add(sys, 'UnitDelay', 'MM_cumdly', 'InitialCondition', '0', 'SampleTime', 'Ts_hour');
    add(sys, 'Gain', 'MM_dem', 'Gain', 'CD');
    add(sys, 'Sum', 'MM_bill', 'Inputs', '++');
    sig(sys, 'MM_cost/1', 'MM_rate/1');
    sig(sys, 'MM_grid/1', 'MM_rate/2');
    sig(sys, 'MM_rate/1', 'MM_hcost/1');
    sig(sys, 'MM_hcost/1', 'MM_cumsum/1');
    sig(sys, 'MM_cumdly/1', 'MM_cumsum/2');
    sig(sys, 'MM_cumsum/1', 'MM_cumdly/1');
    sig(sys, 'MM_peakmax/1', 'MM_dem/1');
    sig(sys, 'MM_cumsum/1', 'MM_bill/1');
    sig(sys, 'MM_dem/1', 'MM_bill/2');

    % ---- grid-only reference (no PV, no battery)
    add(sys, 'Product', 'MM_rrate');
    add(sys, 'Gain', 'MM_rhcost', 'Gain', 'dt');
    add(sys, 'Sum', 'MM_rcumsum', 'Inputs', '++');
    add(sys, 'UnitDelay', 'MM_rcumdly', 'InitialCondition', '0', 'SampleTime', 'Ts_hour');
    add(sys, 'Gain', 'MM_rkva', 'Gain', '1/PF_site');
    add(sys, 'MinMax', 'MM_rpeakmax', 'Function', 'max', 'Inputs', '2');
    add(sys, 'UnitDelay', 'MM_rpeakdly', 'InitialCondition', '0', 'SampleTime', 'Ts_hour');
    add(sys, 'Gain', 'MM_rdem', 'Gain', 'CD');
    add(sys, 'Sum', 'MM_rbill', 'Inputs', '++');
    sig(sys, 'MM_cost/1', 'MM_rrate/1');
    sig(sys, 'MM_load/1', 'MM_rrate/2');
    sig(sys, 'MM_rrate/1', 'MM_rhcost/1');
    sig(sys, 'MM_rhcost/1', 'MM_rcumsum/1');
    sig(sys, 'MM_rcumdly/1', 'MM_rcumsum/2');
    sig(sys, 'MM_rcumsum/1', 'MM_rcumdly/1');
    sig(sys, 'MM_load/1', 'MM_rkva/1');
    sig(sys, 'MM_rkva/1', 'MM_rpeakmax/1');
    sig(sys, 'MM_rpeakdly/1', 'MM_rpeakmax/2');
    sig(sys, 'MM_rpeakmax/1', 'MM_rpeakdly/1');
    sig(sys, 'MM_rpeakmax/1', 'MM_rdem/1');
    sig(sys, 'MM_rcumsum/1', 'MM_rbill/1');
    sig(sys, 'MM_rdem/1', 'MM_rbill/2');

    % ---- electrical measurement at the point of connection (end-of-hour sample)
    add(sys, 'Constant', 'MM_scale', 'Value', 'sps_phasor_scale');
    add(sys, 'MF:blk_POC_Power.m', 'MM_poc');
    add(sys, 'Mux', 'MM_pocmux', 'Inputs', '4');
    add(sys, 'ToWorkspace', 'MM_pocws', 'VariableName', 'poc_log', 'SaveFormat', 'Array', ...
        'MaxDataPoints', 'inf', 'SampleTime', '[Ts_hour Ts_hour-1]');
    sig(sys, 'MM_V/1', 'MM_poc/1');
    sig(sys, 'MM_I/1', 'MM_poc/2');
    sig(sys, 'MM_scale/1', 'MM_poc/3');
    sig(sys, 'MM_poc/1', 'MM_pocmux/1');
    sig(sys, 'MM_poc/2', 'MM_pocmux/2');
    sig(sys, 'MM_poc/3', 'MM_pocmux/3');
    sig(sys, 'MM_poc/4', 'MM_pocmux/4');
    sig(sys, 'MM_pocmux/1', 'MM_pocws/1');

    % ---- logging: one 19-column matrix, one row per hour (start-of-hour sample)
    % 1 Ppv 2 Pload 3 lambda 4 Pch 5 Pdis 6 Pgrid 7 Pcurt 8 Pgrid_kVA 9 Ppeak_kVA
    % 10 E_kWh 11 SOC_pct 12 ych 13 ydis 14 solve_ok 15 hourly_cost
    % 16 cum_energy_cost 17 demand_charge 18 cum_bill 19 grid_only_cum_bill
    add(sys, 'Mux', 'MM_logmux', 'Inputs', '19');
    add(sys, 'ToWorkspace', 'MM_logws', 'VariableName', 'sim_log', 'SaveFormat', 'Array', ...
        'MaxDataPoints', 'inf', 'SampleTime', 'Ts_hour');
    sig(sys, 'MM_pvdemux/1', 'MM_logmux/1');
    sig(sys, 'MM_load/1', 'MM_logmux/2');
    sig(sys, 'MM_cost/1', 'MM_logmux/3');
    sig(sys, 'MM_bdemux/3', 'MM_logmux/4');
    sig(sys, 'MM_bdemux/4', 'MM_logmux/5');
    sig(sys, 'MM_grid/1', 'MM_logmux/6');
    sig(sys, 'MM_curt/1', 'MM_logmux/7');
    sig(sys, 'MM_kva/1', 'MM_logmux/8');
    sig(sys, 'MM_peakmax/1', 'MM_logmux/9');
    sig(sys, 'MM_bdemux/1', 'MM_logmux/10');
    sig(sys, 'MM_bdemux/2', 'MM_logmux/11');
    sig(sys, 'MM_ych/1', 'MM_logmux/12');
    sig(sys, 'MM_ydis/1', 'MM_logmux/13');
    sig(sys, 'MM_ok/1', 'MM_logmux/14');
    sig(sys, 'MM_hcost/1', 'MM_logmux/15');
    sig(sys, 'MM_cumsum/1', 'MM_logmux/16');
    sig(sys, 'MM_dem/1', 'MM_logmux/17');
    sig(sys, 'MM_bill/1', 'MM_logmux/18');
    sig(sys, 'MM_rbill/1', 'MM_logmux/19');
    sig(sys, 'MM_logmux/1', 'MM_logws/1');

    % ---- "Microgrid Measures" scopes
    add(sys, 'Scope', 'MM_sc_V');
    add(sys, 'Mux', 'MM_sc_P_mux', 'Inputs', '3');
    add(sys, 'Scope', 'MM_sc_P');
    add(sys, 'Scope', 'MM_sc_SOC');
    add(sys, 'Scope', 'MM_sc_price');
    add(sys, 'Mux', 'MM_sc_PV_mux', 'Inputs', '3');
    add(sys, 'Scope', 'MM_sc_PV');
    sig(sys, 'MM_poc/4', 'MM_sc_V/1');
    sig(sys, 'MM_grid/1', 'MM_sc_P_mux/1');
    sig(sys, 'MM_poc/1', 'MM_sc_P_mux/2');
    sig(sys, 'MM_load/1', 'MM_sc_P_mux/3');
    sig(sys, 'MM_sc_P_mux/1', 'MM_sc_P/1');
    sig(sys, 'MM_bdemux/2', 'MM_sc_SOC/1');
    sig(sys, 'MM_cost/1', 'MM_sc_price/1');
    sig(sys, 'MM_pvdemux/1', 'MM_sc_PV_mux/1');
    sig(sys, 'MM_pvdemux/2', 'MM_sc_PV_mux/2');
    sig(sys, 'MM_pvdemux/3', 'MM_sc_PV_mux/3');
    sig(sys, 'MM_sc_PV_mux/1', 'MM_sc_PV/1');
end

%% =====================================================================
%% helpers
%% =====================================================================
function issue(msg)
    L = getappdata(0, 'EMS_build_issues');
    if isempty(L), L = {}; end
    L{end+1} = msg;
    setappdata(0, 'EMS_build_issues', L);
end

function tf = sps_available()
    tf = false;
    try
        load_system('powerlib');
        tf = true;
    catch
    end
end

function lib = alias2lib(alias)
    switch alias
        case 'Constant',     lib = 'simulink/Sources/Constant';
        case 'DigitalClock', lib = 'simulink/Sources/Digital Clock';
        case 'Gain',         lib = 'simulink/Math Operations/Gain';
        case 'Sum',          lib = 'simulink/Math Operations/Sum';
        case 'Product',      lib = 'simulink/Math Operations/Product';
        case 'MinMax',       lib = 'simulink/Math Operations/MinMax';
        case 'Saturation',   lib = 'simulink/Discontinuities/Saturation';
        case 'UnitDelay',    lib = 'simulink/Discrete/Unit Delay';
        case 'Mux',          lib = 'simulink/Signal Routing/Mux';
        case 'Demux',        lib = 'simulink/Signal Routing/Demux';
        case 'Goto',         lib = 'simulink/Signal Routing/Goto';
        case 'From',         lib = 'simulink/Signal Routing/From';
        case 'ToWorkspace',  lib = 'simulink/Sinks/To Workspace';
        case 'Scope',        lib = 'simulink/Sinks/Scope';
        case 'Terminator',   lib = 'simulink/Sinks/Terminator';
        otherwise
            error('build_EMS_Simulink_model:alias', 'Unknown block alias %s', alias);
    end
end

function c = sps_paths(kind)
    switch kind
        case 'Source3ph',  c = {'powerlib/Electrical Sources/Three-Phase Source'};
        case 'Trafo3ph',   c = {'powerlib/Elements/Three-Phase Transformer (Two Windings)'};
        case 'Breaker3ph', c = {'powerlib/Elements/Three-Phase Breaker'};
        case 'RLCLoad3ph', c = {'powerlib/Elements/Three-Phase Series RLC Load'};
        case 'DynLoad3ph', c = {'powerlib/Elements/Three-Phase Dynamic Load'};
        case 'VI3ph',      c = {'powerlib/Measurements/Three-Phase V-I Measurement'};
        otherwise
            error('build_EMS_Simulink_model:kind', 'Unknown SPS kind %s', kind);
    end
end

% function pos = nextpos(sys, name)
%     % Simple auto-layout: a grid per (sub)system; device clusters at the right.
%     persistent cnt
%     if ischar(sys) && nargin == 2 && strcmp(name, 'RESET')
%         cnt = containers.Map('KeyType', 'char', 'ValueType', 'double');
%         pos = [];
%         return
%     end
%     if isempty(cnt)
%         cnt = containers.Map('KeyType', 'char', 'ValueType', 'double');
%     end
%     tok = regexp(name, '^(VL|CL|PV|ES)_', 'tokens', 'once');
%     if isempty(tok)
%         key = sys;  x0 = 30;  y0 = 30;  cols = 7;
%     else
%         key = [sys, '|', tok{1}];  cols = 5;
%         switch tok{1}
%             case 'VL', x0 = 2000;  y0 = 30;
%             case 'CL', x0 = 2000;  y0 = 400;
%             case 'PV', x0 = 2000;  y0 = 560;
%             otherwise, x0 = 2000;  y0 = 900;
%         end
%     end
%     if isKey(cnt, key), n = cnt(key); else, n = 0; end
%     cnt(key) = n + 1;
%     r = floor(n / cols);  c = mod(n, cols);
%     pos = [x0 + c*150, y0 + r*90, x0 + c*150 + 110, y0 + r*90 + 45];
% end

function pos = nextpos(sys, name)
    % Simple auto-layout: a grid per (sub)system; device clusters at the right.
    persistent cnt
    if (isempty(sys) || ischar(sys)) && nargin == 2 && strcmp(name, 'RESET')
        cnt = containers.Map('KeyType', 'char', 'ValueType', 'double');
        pos = [];
        return
    end
    if isempty(cnt)
        cnt = containers.Map('KeyType', 'char', 'ValueType', 'double');
    end
    tok = regexp(name, '^(VL|CL|PV|ES)_', 'tokens', 'once');
    if isempty(tok)
        key = sys;  x0 = 30;  y0 = 30;  cols = 7;
    else
        key = [sys, '|', tok{1}];  cols = 5;
        switch tok{1}
            case 'VL', x0 = 2000;  y0 = 30;
            case 'CL', x0 = 2000;  y0 = 400;
            case 'PV', x0 = 2000;  y0 = 560;
            otherwise, x0 = 2000;  y0 = 900;
        end
    end
    if isKey(cnt, key), n = cnt(key); else, n = 0; end
    cnt(key) = n + 1;
    r = floor(n / cols);  c = mod(n, cols);
    pos = [x0 + c*150, y0 + r*90, x0 + c*150 + 110, y0 + r*90 + 45];
end

function b = add(sys, alias, name, varargin)
    b = [sys, '/', name];
    if strncmp(alias, 'MF:', 3)
        addmf(sys, name, alias(4:end));
        return
    end
    add_block(alias2lib(alias), b, 'Position', nextpos(sys, name));
    for i = 1:2:numel(varargin)
        setp(b, varargin{i}, varargin{i+1});
    end
end

function addmf(sys, name, srcfile)
    % MATLAB Function block whose code is loaded from a plain .m file.
    b = [sys, '/', name];
    p = nextpos(sys, name);
    add_block('simulink/User-Defined Functions/MATLAB Function', b, ...
        'Position', [p(1) p(2) p(1)+130 p(2)+60]);
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', b);
    if isempty(ch)
        error('build_EMS_Simulink_model:noChart', ...
            'Could not find the MATLAB Function chart for block %s', b);
    end
    ch.Script = fileread(fullfile(fileparts(mfilename('fullpath')), srcfile));
end

function b = addsps(sys, name, kind)
    b = [sys, '/', name];
    cands = sps_paths(kind);
    for i = 1:numel(cands)
        try
            add_block(cands{i}, b, 'Position', nextpos(sys, name));
            return
        catch
        end
    end
    issue(sprintf('Could not add SPS block %s (tried %s).', name, strjoin(cands, ' | ')));
    b = '';
end

function ok = setp(blk, name, value, prompt)
    % Set a parameter by its internal name; if that fails, find the
    % parameter whose dialog prompt matches the given text.
    ok = false;
    try
        set_param(blk, name, value);
        ok = true;
        return
    catch
    end
    if nargin >= 4 && ~isempty(prompt)
        try
            dp = get_param(blk, 'DialogParameters');
            fn = fieldnames(dp);
            for i = 1:numel(fn)
                q = dp.(fn{i});
                if isfield(q, 'Prompt') && ~isempty(regexpi(q.Prompt, prompt, 'once'))
                    set_param(blk, fn{i}, value);
                    ok = true;
                    return
                end
            end
        catch
        end
    end
    issue(sprintf('Could not set "%s" = %s on %s - please set it by hand.', name, value, blk));
end

function sub(sys, name, pos, color)
    add_block('built-in/Subsystem', [sys, '/', name], 'Position', pos, 'BackgroundColor', color);
end

function sig(sys, src, dst)
    add_line(sys, src, dst, 'autorouting', 'on');
end

function sigsps(sys, src, dst)
    % signal connection that depends on an SPS block exposing the port
    try
        add_line(sys, src, dst, 'autorouting', 'on');
    catch ME
        issue(sprintf('Could not connect %s -> %s (%s).', src, dst, ME.message));
    end
end

function tagout(sys, name, tag)
    add(sys, 'Goto', name, 'GotoTag', tag, 'TagVisibility', 'global');
end

function tagin(sys, name, tag)
    add(sys, 'From', name, 'GotoTag', tag);
end

function phys3(sys, srcName, srcSide, dstName, dstSide)
    % connect the three phases (A,B,C) of one block to another
    try
        p1 = get_param([sys, '/', srcName], 'PortHandles');
        p2 = get_param([sys, '/', dstName], 'PortHandles');
        a = p1.(srcSide);
        b = p2.(dstSide);
        for i = 1:3
            add_line(sys, a(i), b(i));
        end
    catch ME
        issue(sprintf('Could not connect %s.%s -> %s.%s (%s).', ...
            srcName, srcSide, dstName, dstSide, ME.message));
    end
end

function group_device(mdl, prefix, newname, pos, color)
    % Wrap all blocks named PREFIX_* into one subsystem block. The signals
    % travel by tags, so only the three power lines cross the boundary and
    % Simulink creates those ports automatically.
    try
        all_b = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');
        nm = get_param(all_b, 'Name');
        sel = all_b(~cellfun(@isempty, regexp(nm, ['^', prefix, '_'], 'once')));
        if isempty(sel), return, end
        hs = zeros(1, numel(sel));
        for i = 1:numel(sel), hs(i) = get_param(sel{i}, 'Handle'); end
        before = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
        Simulink.BlockDiagram.createSubsystem(hs);
        after = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
        nb = setdiff(after, before);
        set_param(nb{1}, 'Name', newname);
        set_param([mdl, '/', newname], 'Position', pos, 'BackgroundColor', color);
    catch ME
        issue(sprintf(['Could not wrap the %s blocks into one subsystem (%s). They stay as ' ...
            'separate blocks, which is functionally identical.'], newname, ME.message));
    end
end
