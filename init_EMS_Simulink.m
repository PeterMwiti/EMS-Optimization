% % init_EMS_Simulink.m
% % Single source of truth for the Simulink microgrid + EMS model (MAT2 dataset).
% % Every parameter and data array the model uses is defined HERE, in the
% % base workspace, and the model re-runs this script automatically
% % (PreLoadFcn / InitFcn). Edit a number here and press Run -- no rebuild
% % needed (except for changes that alter block structure).
% %
% % EMS ON/OFF: set EMS_enable = 0 in the base workspace (or in the constant
% % block "EMS_ON_OFF" on the model) for the BASELINE system (battery idle);
% % 1 = EMS on. If EMS_enable already exists it is left alone.
% %
% % Data comes from EMS_input_data2.m (data_source = MAT2), so the Simulink
% % model and the MATLAB-only wrapper are fed by exactly the same numbers
% % and the same forecast-noise seed/order as MILP_MPCwrapper.m.
% 
% if ~exist('EMS_enable', 'var') || isempty(EMS_enable)
%     EMS_enable = 1;
% end
% 
% %% ---------------- time base ----------------
% Ts_hour   = 3600;     % s, the EMS acts once per hour (MILP resolution)
% T_horizon = 24;       % h, MILP look-ahead window (must match blk_Forecast_Window.m)
% Nsim      = 72;       % h, simulated hours (3 days of the cyclic 24 h templates)
% N_total   = Nsim + T_horizon - 1;
% 
% %% ---------------- electrical system (Simscape Electrical / Specialized Power Systems) ----------------
% f_sys       = 50;       % Hz, system frequency (Kenya)
% V_grid_LL   = 33e3;     % V, KPLC sub-transmission / feeder side (line-to-line rms)
% V_bus_LL    = 415;      % V, site low-voltage bus (line-to-line rms)
% S_trafo     = 2e6;      % VA, step-down transformer rating (assumption: covers ~1.14 MVA peak)
% trafo_R_pu  = 0.01;     % pu, total transformer resistance (split equally over both windings)
% trafo_X_pu  = 0.06;     % pu, total leakage reactance (typical 5-6 %)
% Ssc_grid    = 500e6;    % VA, assumed 3-phase short-circuit level of the 33 kV grid
% XR_grid     = 7;        % X/R ratio of the grid equivalent
% Breaker_closed = 1;     % substation breaker command: 1 = closed (grid connected), 0 = open
% Qref_kvar   = 0;        % kvar, reactive-power reference of the ESS inverter (as in the reference model)
% sps_phasor_scale = 1;   % 1 if SPS phasor measurements are RMS, 0.5 if PEAK (run_EMS_Simulink calibrates this)
% 
% %% ---------------- site / tariff parameters ----------------
% PF_site   = 0.91;     % scalar power factor, kW -> kVA (Step 5)  (0.91 = MILP_MPCwrapper.m and sizing_pso3.py)
% dt        = 1;        % h
% CD        = 1100;     % KES/kVA, CI1 demand charge
% rho       = 15;       % KES/kWh, soft-cap penalty weight (Step 7)
% Pgrid_max = 803.1;    % kW, grid import limit (same as MILP_MPCwrapper.m)
% 
% %% ---------------- ESS (battery + inverter), PSO-sized ----------------
% % Same battery model as sizing_pso3.py and MILP_MPCwrapper.m (MAT2 case):
% %   usable window = soc_min..soc_max of ( bat_fade x nominal capacity )
% eta_ch    = 0.95;     % charge efficiency
% eta_dis   = 0.95;     % discharge efficiency
% % Ecap_nom  = 355.8;    % kWh, nominal (PSO-sized) battery capacity
% Ecap_nom  = 414.1;
% bat_fade  = 0.90;     % mean-life capacity factor (sizing: bat_fade_avg)
% soc_min   = 0.15;     % SOC floor   (sizing: soc_min)
% soc_max   = 0.90;     % SOC ceiling (sizing: soc_max)
% % NOTE: Ecap below is the EFFECTIVE capacity. The model (ES_SOC_pct gain 100/Ecap)
% % and run_EMS_Simulink.m use it for the SOC percentage, as MILP_MPCwrapper.m now does.
% Ecap      = bat_fade*Ecap_nom;   % kWh, effective capacity
% Emin      = soc_min*Ecap;
% Emax      = soc_max*Ecap;
% % Pch_max   = 104;      % kW, inverter charge limit (PSO-sized)
% % Pdis_max  = 104;
% Pch_max   = 112.1;    % match MILP_MPCwrapper.m (was 104)
% Pdis_max  = 112.1;% kW, inverter discharge limit
% E0_init   = Emin;   % start at mid-SOC
% 
% %% ---------------- load and solar ----------------
% Pload_const = 1e-6;    % kW, constant (always-on) load
% % Ppv_rated   = 924;  
% Ppv_rated = 920.3;% kWp (PSO-sized)
% pv_derate   = 0.95*0.97*0.94;   % = eta_pv*pv_losses*pv_deg_avg of sizing_pso3.py (0.8662):
%                                 % the sizing counts only this share of kWp x GTI/1000 as real PV output
% load_col    = 2;      % column of loadData_kW in pvLoadPriceData.mat (2 = Office Building)
% Pload_peak  = 695;    % kW, used only for the Pcap floor (see EMS_input_data2.m)
% Ppeak_initial = 0;    % kVA, starting demand floor (same as MILP_MPCwrapper.m, MAT2)
% forecast_noise = 0.08;% 8 % forecast error on load and PV
% 
% % Real-time rules (blk_Realtime_Rules.m): applied between the MILP command and the battery,
% % same two rules as in MILP_MPCwrapper.m. Set to 0 to see the plain MILP behaviour.
% use_realtime_rules = 1;
% curtailment_target = 0.05;      % sizing_pso3.py curt_cap
% % order: Pch_max, Emax, eta_ch, dt, use_realtime_rules
% rtvec = [Pch_max, Emax, eta_ch, dt, use_realtime_rules];
% 
% % data_params = struct('Ppv_rated', Ppv_rated, 'Pload_base', Pload_const, ...
% %     'Pload_peak', Pload_peak, 'data_source', 'MAT2', 'pv_day_type', 'clear', ...
% %     'load_col', load_col, 'pv_derate', pv_derate);
% 
% % data_params = struct('Ppv_rated', Ppv_rated, 'Pload_base', Pload_const, ...
% %     'Pload_peak', Pload_peak, 'data_source', 'MAT2', ...
% %     'pv_day_type', {{'cloudy', 'clear', 'clear'}}, ...
% %     'load_col', load_col, 'pv_derate', pv_derate);
% 
% % data_params = struct('Ppv_rated', Ppv_rated, 'Pload_base', Pload_const, ...
% %     'Pload_peak', Pload_peak, 'data_source', 'MENDELEY', ...
% %     'mendeley_file', 'Commercial-Wastewater Treatment Plant.csv', ...
% %     'pv_day_type', {{'clear', 'cloudy', 'partlyCloudy'}}, ...
% %     'load_col', load_col, 'pv_derate', pv_derate);%'mendeley_file', 'Reference-Hospital.csv', ...
% 
% %% ---------------- data source selector ----------------
% % Options:
% %   'MAT2'
% %   'THIWASCO'
% %   any Mendeley CSV filename, e.g. 'Reference-Hospital.csv',
% %   'Commercial-Wastewater Treatment Plant.csv', 'Commercial-Supermarket.csv'
% source_choice = 'Reference-Hospital.csv';
% 
% mendeley_file = '';
% if endsWith(source_choice, '.csv', 'IgnoreCase', true)
%     data_source   = 'MENDELEY';
%     mendeley_file = source_choice;
% else
%     data_source   = upper(source_choice);   % 'MAT2' or 'THIWASCO'
%     mendeley_file = '';
% end
% 
% data_params = struct( ...
%     'Ppv_rated',    Ppv_rated, ...
%     'Pload_base',   Pload_const, ...
%     'Pload_peak',   Pload_peak, ...
%     'data_source',  data_source, ...
%     'mendeley_file', mendeley_file, ...
%     'start_hour',   1, ...
%     'load_scale',   1.0, ...
%     'pv_day_type',  {{'clear', 'cloudy', 'partlyCloudy'}}, ...
%     'load_col',     load_col, ...
%     'pv_derate',    pv_derate);
% 
% 
% [Ppv_act, Pload_act, lambda_all, Pcap_all, ~] = EMS_input_data2(N_total, data_params);
% 
% % "Actual" signals, split the way the physical system is built:
% % (pv_derate is included in Ppv_act, so GTI_all is the DERATED "effective" irradiance; the
% %  Irradiance_Profiles gain Ppv_rated/1000 then gives exactly Ppv_act again.)
% GTI_all  = Ppv_act ./ (Ppv_rated/1000);   % W/m^2, effective irradiance (Irradiance Profiles block)
% Pvar_all = Pload_act - Pload_const;       % kW, variable load (Variable Load block); constant is its own block
% 
% % "Forecast" signals seen by the EMS (frozen forecast error, as in the wrapper):
% rng(42);
% Ppv_fc_all   = max(Ppv_act   .* (1 + forecast_noise*randn(N_total, 1)), 0);
% Pload_fc_all = max(Pload_act .* (1 + forecast_noise*randn(N_total, 1)), 0);
% 
% %% ---------------- parameter vector handed to the MILP block ----------------
% % order: dt, eta_ch, eta_dis, Emin, Emax, Pch_max, Pdis_max, Pgrid_max, CD, rho, PF
% pvec = [dt, eta_ch, eta_dis, Emin, Emax, Pch_max, Pdis_max, Pgrid_max, CD, rho, PF_site];
% 
% % Same parameters as a struct (used by the pure-MATLAB cross-check)
% p_ems = struct('dt', dt, 'eta_ch', eta_ch, 'eta_dis', eta_dis, 'Emin', Emin, ...
%     'Emax', Emax, 'Pch_max', Pch_max, 'Pdis_max', Pdis_max, 'Pgrid_max', Pgrid_max, ...
%     'CD', CD, 'rho', rho, 'PF', PF_site);

% init_EMS_Simulink.m
% Single source of truth for the Simulink microgrid + EMS model.
% Every parameter and data array the model uses is defined HERE, in the
% base workspace, and the model re-runs this script automatically
% (PreLoadFcn / InitFcn). Edit a number here and press Run -- no rebuild
% needed (except for changes that alter block structure).
%
% EMS ON/OFF: set EMS_enable = 0 in the base workspace (or in the constant
% block "EMS_ON_OFF" on the model) for the BASELINE system (battery idle);
% 1 = EMS on. If EMS_enable already exists it is left alone.
%
% Data comes from EMS_input_data2.m so the Simulink model and the
% MATLAB-only wrapper are fed by the same numbers and forecast-noise
% seed/order as MILP_MPCwrapper.m.

if ~exist('EMS_enable', 'var') || isempty(EMS_enable)
    EMS_enable = 1;
end

%% ---------------- electrical system (Simscape Electrical / Specialized Power Systems) ----------------
f_sys       = 50;       % Hz, system frequency (Kenya)
V_grid_LL   = 33e3;     % V, KPLC sub-transmission / feeder side (line-to-line rms)
V_bus_LL    = 415;      % V, site low-voltage bus (line-to-line rms)
S_trafo     = 2e6;      % VA, step-down transformer rating (assumption: covers ~1.14 MVA peak)
trafo_R_pu  = 0.01;     % pu, total transformer resistance (split equally over both windings)
trafo_X_pu  = 0.06;     % pu, total leakage reactance (typical 5-6 %)
Ssc_grid    = 500e6;    % VA, assumed 3-phase short-circuit level of the 33 kV grid
XR_grid     = 7;        % X/R ratio of the grid equivalent
Breaker_closed = 1;     % substation breaker command: 1 = closed (grid connected), 0 = open
Qref_kvar   = 0;        % kvar, reactive-power reference of the ESS inverter (as in the reference model)
sps_phasor_scale = 1;   % 1 if SPS phasor measurements are RMS, 0.5 if PEAK (run_EMS_Simulink calibrates this)

%% ---------------- site / tariff parameters ----------------
PF_site   = 0.91;     % scalar power factor, kW -> kVA (Step 5)  (0.91 = MILP_MPCwrapper.m and sizing_pso3.py)
dt        = 1;        % h
CD        = 1100;     % KES/kVA, CI1 demand charge
rho       = 15;       % KES/kWh, soft-cap penalty weight (Step 7)
Pgrid_max = 803.1;    % kW, grid import limit (same as MILP_MPCwrapper.m)

%% ---------------- ESS (battery + inverter), PSO-sized ----------------
% Same battery model as sizing_pso3.py and MILP_MPCwrapper.m (MAT2 case):
%   usable window = soc_min..soc_max of ( bat_fade x nominal capacity )
eta_ch    = 0.95;     % charge efficiency
eta_dis   = 0.95;     % discharge efficiency
Ecap_nom  = 151;    % kWh, nominal (PSO-sized) battery capacity
bat_fade  = 0.90;     % mean-life capacity factor (sizing: bat_fade_avg)
soc_min   = 0.15;     % SOC floor   (sizing: soc_min)
soc_max   = 0.90;     % SOC ceiling (sizing: soc_max)
% NOTE: Ecap below is the EFFECTIVE capacity. The model (ES_SOC_pct gain 100/Ecap)
% and run_EMS_Simulink.m use it for the SOC percentage, as MILP_MPCwrapper.m now does.
Ecap      = bat_fade*Ecap_nom;   % kWh, effective capacity
Emin      = soc_min*Ecap;
Emax      = soc_max*Ecap;
Pch_max   = 124.5;    % kW, inverter charge limit (match MILP_MPCwrapper.m)
Pdis_max  = 124.5;    % kW, inverter discharge limit
E0_init   = Emin;     % start at min-SOC floor

%% ---------------- load and solar ----------------
Pload_const = 1e-6;   % kW, constant (always-on) load (near-zero when total load comes from CSV/dataset)
Ppv_rated   = 539.5;  % kWp (PSO-sized)
pv_derate   = 0.95*0.97*0.94;   % = eta_pv*pv_losses*pv_deg_avg of sizing_pso3.py (0.8662):
                                % the sizing counts only this share of kWp x GTI/1000 as real PV output
load_col    = 2;      % column of loadData_kW in pvLoadPriceData.mat (2 = Office Building)
Pload_peak  = 742.9;    % kW, used only for the Pcap floor (see EMS_input_data2.m)
Ppeak_initial = 0;    % kVA, starting demand floor (same as MILP_MPCwrapper.m, MAT2)
forecast_noise = 0.08;% 8 % forecast error on load and PV

% Real-time rules (blk_Realtime_Rules.m): applied between the MILP command and the battery,
% same two rules as in MILP_MPCwrapper.m. Set to 0 to see the plain MILP behaviour.
use_realtime_rules = 1;
curtailment_target = 0.05;      % sizing_pso3.py curt_cap
% order: Pch_max, Emax, eta_ch, dt, use_realtime_rules
rtvec = [Pch_max, Emax, eta_ch, dt, use_realtime_rules];

%% ---------------- data source (single edit point) ----------------
% Set to 'MAT2', 'THIWASCO', or any Mendeley CSV filename
% (e.g., 'Reference-Hospital.csv', 'Commercial-Wastewater Treatment Plant.csv')
data_source = 'Reference-Hospital.csv';

if endsWith(data_source, '.csv', 'IgnoreCase', true)
    loader_source = 'MENDELEY';
    mendeley_file = data_source;
else
    loader_source = upper(data_source);   % 'MAT2' or 'THIWASCO'
    mendeley_file = '';
end

%% ---------------- time base ----------------
Ts_hour = 3600;     % s, the EMS acts once per hour (MILP resolution)
if strcmp(loader_source, 'THIWASCO')
    T_horizon = 24;   % h, MILP look-ahead window (must match blk_Forecast_Window.m)
    Nsim      = 145;  % h, 145 + 24 - 1 = 168 (full real THIWASCO week)
else
    T_horizon = 24;   % h, MILP look-ahead window (must match blk_Forecast_Window.m)
    Nsim      = 168;   % h, simulated hours (3 days of the cyclic 24 h templates / CSV)
end
N_total = Nsim + T_horizon - 1;


data_params = struct( ...
    'Ppv_rated',     Ppv_rated, ...
    'Pload_base',    Pload_const, ...
    'Pload_peak',    Pload_peak, ...
    'data_source',   loader_source, ...
    'mendeley_file', mendeley_file, ...
    'start_hour',    1, ...
    'load_scale',    1.0, ...
    'pv_day_type',   {{'clear', 'cloudy', 'partlyCloudy', 'clear', 'partlyCloudy', 'cloudy' ...
    'clear', 'clear', 'partlyCloudy', 'cloudy', 'partlyCloudy', 'clear' ...
    'cloudy', 'partlyCloudy', 'clear', 'cloudy', 'cloudy', 'partlyCloudy' ...
   'clear', 'partlyCloudy', 'cloudy', 'clear', 'partlyCloudy', 'clear' ...
  'cloudy', 'partlyCloudy', 'clear', 'cloudy', 'clear', 'partlyCloudy' }}, ...
    'load_col',      load_col, ...
    'pv_derate',     pv_derate);

[Ppv_act, Pload_act, lambda_all, Pcap_all, ~] = EMS_input_data2(N_total, data_params);


% "Actual" signals, split the way the physical system is built:
% (pv_derate is included in Ppv_act, so GTI_all is the DERATED "effective" irradiance; the
%  Irradiance_Profiles gain Ppv_rated/1000 then gives exactly Ppv_act again.)
GTI_all  = Ppv_act ./ (Ppv_rated/1000);   % W/m^2, effective irradiance (Irradiance Profiles block)
Pvar_all = Pload_act - Pload_const;       % kW, variable load (Variable Load block); constant is its own block

% "Forecast" signals seen by the EMS (frozen forecast error, as in the wrapper):
rng(42);
Ppv_fc_all   = max(Ppv_act   .* (1 + forecast_noise*randn(N_total, 1)), 0);
Pload_fc_all = max(Pload_act .* (1 + forecast_noise*randn(N_total, 1)), 0);

%% ---------------- parameter vector handed to the MILP block ----------------
% order: dt, eta_ch, eta_dis, Emin, Emax, Pch_max, Pdis_max, Pgrid_max, CD, rho, PF
pvec = [dt, eta_ch, eta_dis, Emin, Emax, Pch_max, Pdis_max, Pgrid_max, CD, rho, PF_site];

% Same parameters as a struct (used by the pure-MATLAB cross-check)
p_ems = struct('dt', dt, 'eta_ch', eta_ch, 'eta_dis', eta_dis, 'Emin', Emin, ...
    'Emax', Emax, 'Pch_max', Pch_max, 'Pdis_max', Pdis_max, 'Pgrid_max', Pgrid_max, ...
    'CD', CD, 'rho', rho, 'PF', PF_site);
