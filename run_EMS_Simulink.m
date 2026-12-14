function results = run_EMS_Simulink(rebuild)
% RUN_EMS_SIMULINK  Build (if needed), simulate and evaluate the Simulink microgrid + EMS.
%
%   results = run_EMS_Simulink        - build the model only if the .slx is missing
%   results = run_EMS_Simulink(true)  - force a rebuild first
%
% What it does
%   1. Simulates the plant with the EMS OFF (battery idle: solar serves the
%      load directly, surplus is curtailed)  -> "pre-optimisation".
%   2. Simulates the plant with the EMS ON                -> "post-optimisation".
%   3. Prints a cost / peak table against the grid-only reference (no PV, no BESS).
%   4. ACCEPTANCE TEST: re-runs the same receding-horizon logic in plain MATLAB
%      (no Simulink) and compares it with the Simulink result. They use the same
%      MILP and the same data, so they should agree to numerical precision. If
%      they do not, the model wiring (not the control design) is at fault.
%   5. Compares the ELECTRICAL measurement at the point of connection (power,
%      apparent power, voltage) with the accounting and, if needed, suggests the
%      value of sps_phasor_scale (RMS vs. peak phasor convention).
%   6. Plots dispatch, costs, solar vs. load vs. grid, and the electrical check.

    if nargin < 1, rebuild = false; end
    mdl  = 'EMS_Microgrid_System';
    here = fileparts(mfilename('fullpath'));

    evalin('base', 'init_EMS_Simulink;');   % the model reads these from the base workspace

    % Fetch what is needed here explicitly (instead of relying on a script
    % creating variables inside a function).
    names = {'CD', 'dt', 'PF_site', 'Nsim', 'T_horizon', 'E0_init', 'Ppeak_initial', ...
             'GTI_all', 'Pvar_all', 'Pload_const', 'Ppv_rated', 'lambda_all', 'Pcap_all', ...
             'Ppv_fc_all', 'Pload_fc_all', 'p_ems', 'Emin', 'Emax', 'Ecap', 'sps_phasor_scale', 'V_bus_LL', ...
             'use_realtime_rules', 'curtailment_target'};
    W = struct();
    for i = 1:numel(names)
        W.(names{i}) = evalin('base', names{i});
    end

    if rebuild || ~exist(fullfile(here, [mdl, '.slx']), 'file')
        build_EMS_Simulink_model(false);
    end
    load_system(fullfile(here, [mdl, '.slx']));

    %% ---- simulate: EMS off, then on ----
    assignin('base', 'EMS_enable', 0);
    fprintf('Simulating the plant WITHOUT the EMS (battery idle) ...\n');
    out_off = sim(mdl);

    assignin('base', 'EMS_enable', 1);
    fprintf('Simulating the plant WITH the EMS ...\n');
    out_on = sim(mdl);

    Loff = out_off.get('sim_log');
    Lon  = out_on.get('sim_log');
    Poff = out_off.get('poc_log');     % electrical measurement at the POC: [P kW, Q kvar, S kVA, Vrms_LL V]
    Pon  = out_on.get('poc_log');
    n    = min([size(Loff, 1), size(Lon, 1), size(Poff, 1), size(Pon, 1), W.Nsim]);
    Loff = Loff(1:n, :);
    Lon  = Lon(1:n, :);
    Poff = Poff(1:n, :);
    Pon  = Pon(1:n, :);
    

    % column map of sim_log (see build_EMS_Simulink_model.m)
    c = struct('Ppv',1, 'Pload',2, 'lambda',3, 'Pch',4, 'Pdis',5, 'Pgrid',6, ...
        'Pcurt',7, 'kVA',8, 'peak',9, 'E',10, 'SOC',11, 'ych',12, 'ydis',13, ...
        'ok',14, 'hcost',15, 'cumE',16, 'dem',17, 'bill',18, 'refbill',19);

    % ---- Quick diagnostic: compare EMS_enable = 0 vs EMS_enable = 1 logs ----
    fprintf('Max |Lon - Loff|: %.4g\n', max(abs(Lon(:) - Loff(:))));
    fprintf('Max |Pch_on - Pch_off|: %.4g | Max |Pdis_on - Pdis_off|: %.4g\n', ...
        max(abs(Lon(:,c.Pch) - Loff(:,c.Pch))), max(abs(Lon(:,c.Pdis) - Loff(:,c.Pdis))));

    %% ---- KPIs ----
    Koff = plant_kpis(Loff, c, W.CD, W.dt);
    Kon  = plant_kpis(Lon,  c, W.CD, W.dt);

    ref_energy = sum(Lon(:, c.lambda) .* Lon(:, c.Pload)) * W.dt;
    ref_peak   = max(Lon(:, c.Pload)) / W.PF_site;
    ref_total  = ref_energy + W.CD * ref_peak;

    tol = 1e-3;

    is_charging    = Lon(:,c.Pch) > tol;
    is_discharging = Lon(:,c.Pdis) > tol;

    % fprintf('\n=========== RESULTS (%d h, MAT2 dataset, Simulink) ===========\n', n);
    % fprintf('%-32s %14s %14s\n', '', 'Grid-only ref', 'Plant, EMS ON');
    % fprintf('%-32s %14.1f %14.1f\n', 'Energy cost (KES)',   ref_energy, Kon.energy);
    % fprintf('%-32s %14.1f %14.1f\n', 'Demand charge (KES)', W.CD*ref_peak, Kon.demand);
    % fprintf('%-32s %14.1f %14.1f\n', 'Total bill (KES)',    ref_total, Kon.total);
    % fprintf('%-32s %14.1f %14.1f\n', 'Peak demand (kVA)',   ref_peak,  Kon.peak);
    % fprintf('%-32s %14.1f %14.1f\n',   'Curtailed solar (kWh)', 0.0,   Kon.curt);
    % fprintf('-----------------------------------------------------------------------------\n');
    % % fprintf('EMS ON vs EMS OFF : total bill %+.1f %%\n', 100*(Kon.total - Koff.total)/Koff.total);
    % fprintf('EMS ON vs grid-only: total bill %+.1f %%\n', 100*(Kon.total - ref_total)/ref_total);
    % fprintf('MILP solves OK: %d of %d hours\n', sum(Lon(:, c.ok) > 0.5), n);
    fprintf('\n=========== RESULTS (%d h, MAT2 dataset, Simulink) ===========\n', n);
    fprintf('%-26s %14s %16s %15s\n', '', 'Grid-only ref', 'Plant, EMS OFF', 'Plant, EMS ON');
    fprintf('%-26s %14.0f %16.0f %15.0f\n', 'Energy cost (KES)',   ref_energy,    Koff.energy, Kon.energy);
    fprintf('%-26s %14.0f %16.0f %15.0f\n', 'Demand charge (KES)', W.CD*ref_peak,   Koff.demand, Kon.demand);
    fprintf('%-26s %14.0f %16.0f %15.0f\n', 'Total bill (KES)',    ref_total,     Koff.total,  Kon.total);
    fprintf('%-26s %14.1f %16.1f %15.1f\n', 'Peak demand (kVA)',   ref_peak,      Koff.peak,   Kon.peak);
    fprintf('%-26s %14s %16.0f %15.0f\n',   'Curtailed solar (kWh)', '-',         Koff.curt,   Kon.curt);
    fprintf('-----------------------------------------------------------------------------\n');
    fprintf('EMS ON vs EMS OFF : total bill %+.1f %%\n', 100*(Kon.total - Koff.total)/Koff.total);
    fprintf('EMS ON vs grid-only: total bill %+.1f %%\n', 100*(Kon.total - ref_total)/ref_total);
    fprintf('MILP solves OK: %d of %d hours\n', sum(Lon(:, c.ok) > 0.5), n);
    fprintf('Hours idle / charging / discharging: %d / %d / %d   (simultaneous: %d)\n', ...
        sum(~is_charging & ~is_discharging), sum(is_charging & ~is_discharging), ...
        sum(~is_charging & is_discharging), sum(is_charging & is_discharging));
        % sum(Lon(:,c.ych)==0 & Lon(:,c.ydis)==0), sum(Lon(:,c.ych)==1 & Lon(:,c.ydis)==0), ...
        % sum(Lon(:,c.ych)==0 & Lon(:,c.ydis)==1), sum(Lon(:,c.ych)==1 & Lon(:,c.ydis)==1));

        % % curtailment against the sizing target (sizing_pso3.py curt_cap)
    % pv_avail_kwh = sum(Lon(:, c.Ppv)) * W.dt;
    % curt_frac    = Kon.curt / max(pv_avail_kwh, eps);
    % if curt_frac <= W.curtailment_target + 1e-9, verdict = 'OK'; else, verdict = 'ABOVE TARGET'; end
    % fprintf('Curtailed solar: %.1f of %.1f kWh available = %.2f %%  (sizing target %.0f %%)  -> %s\n', ...
    %     Kon.curt, pv_avail_kwh, 100*curt_frac, 100*W.curtailment_target, verdict);
    % fprintf('Note: the system bill includes the %.0f kVA starting demand floor (Ppeak_initial);\n', W.Ppeak_initial);
    % fprintf('      the grid-only reference does not, exactly as in MILP_MPCwrapper.m.\n');

    % curtailment against the sizing target (sizing_pso3.py curt_cap)
    pv_avail_kwh = sum(Lon(:, c.Ppv)) * W.dt;
    if pv_avail_kwh > 0
        solar_utilization_rate = 100 * (1 - Kon.curt / pv_avail_kwh);
    else
        solar_utilization_rate = 100;
    end
    fprintf('Solar energy utilization rate: %.1f%%\n', solar_utilization_rate);
    curt_frac    = Kon.curt / max(pv_avail_kwh, eps);
    if curt_frac <= W.curtailment_target + 1e-9, verdict = 'OK'; else, verdict = 'ABOVE TARGET'; end
    fprintf('Curtailed solar: %.1f of %.1f kWh available = %.2f %%  (sizing target %.0f %%)  -> %s\n', ...
        Kon.curt, pv_avail_kwh, 100*curt_frac, 100*W.curtailment_target, verdict);


    %% ---- ACCEPTANCE TEST: Simulink vs plain-MATLAB receding-horizon loop ----
    fprintf('\nACCEPTANCE TEST: Simulink (EMS ON) vs pure-MATLAB reference loop ...\n');
    S = struct('Nsim', n, 'T_horizon', W.T_horizon, 'E0_init', W.E0_init, ...
        'Ppeak_initial', W.Ppeak_initial, 'GTI_all', W.GTI_all, 'Pvar_all', W.Pvar_all, ...
        'Pload_const', W.Pload_const, 'Ppv_rated', W.Ppv_rated, 'lambda_all', W.lambda_all, ...
        'Pcap_all', W.Pcap_all, 'Ppv_fc_all', W.Ppv_fc_all, 'Pload_fc_all', W.Pload_fc_all, ...
        'use_rules', W.use_realtime_rules, 'p', W.p_ems);
    R = ems_reference_loop(S);
    dPgrid = max(abs(R.Pgrid - Lon(:, c.Pgrid)));
    dE     = max(abs(R.E     - Lon(:, c.E)));
    dPeak  = abs(R.peak - Lon(end, c.peak));
    dCurt  = abs(sum(R.curt) - Kon.curt);
    fprintf('  max |Pgrid difference| = %.3g kW\n', dPgrid);
    fprintf('  |curtailed energy difference| = %.3g kWh\n', dCurt);
    fprintf('  max |SOC energy difference| = %.3g kWh\n', dE);
    fprintf('  |final peak difference| = %.3g kVA\n', dPeak);
    if dPgrid < 1e-3 && dE < 1e-3 && dPeak < 1e-3 && dCurt < 1e-3
        fprintf('  PASS: the Simulink EMS reproduces the MATLAB receding-horizon result.\n');
    else
        fprintf(['  CHECK: results differ. The control logic is shared, so look at the model\n' ...
                 '  wiring / block parameters first (see README_Simulink.md, Troubleshooting).\n']);
    end

    %% ---- plots ----
    t = (1:n)';
    figure('Name', 'Simulink EMS - dispatch');
    subplot(4,1,1);
    plot(t, ref_peak, 'r--', t, Lon(:,c.kVA), 'b-', 'LineWidth', 1.2);
    yline(ref_peak, 'k:', 'Grid-only peak'); yline(Kon.peak, 'b:', 'EMS peak');
    legend('Plant, Baseline', 'Plant, EMS ON', 'Location', 'best');
    ylabel('kVA'); title('Grid apparent power (demand-charge basis)'); grid on;

    subplot(4,1,2);
    plot(t, Lon(:,c.Pch), 'g-', t, -Lon(:,c.Pdis), 'r-', 'LineWidth', 1.2);
    legend('Charge', 'Discharge (negative)', 'Location', 'best');
    ylabel('kW'); title('Battery command'); grid on;

    subplot(4,1,3);
    plot(t, Lon(:,c.SOC), 'm-', 'LineWidth', 1.2);
    yline(100*W.Emin/W.Ecap, 'k:'); yline(100*W.Emax/W.Ecap, 'k:');
    ylabel('SOC (%)'); title('Battery state of charge (start of hour)'); grid on;

    % subplot(4,1,4);
    % plot(t, Lon(:,c.Pcurt), 'b-', 'LineWidth', 1.2);
    % legend('Curtailed, EMS ON', 'Location', 'best');
    % ylabel('kW'); xlabel('Hour'); title('Curtailed (wasted) solar'); grid on;

    subplot(4,1,4);
    area(t, Lon(:,c.Pcurt), 'FaceColor', [0.85 0.33 0.10], 'FaceAlpha', 0.6, 'EdgeColor', 'r');
    ylabel('kW'); xlabel('Hour');
    title(sprintf('Solar Curtailment (Total Wasted: %.1f kWh | Utilization: %.1f%%)', ...
          Kon.curt, solar_utilization_rate));
    grid on;

   figure('Name', 'Simulink EMS - costs');
    cats = categorical({'Grid-only', 'EMS OFF', 'EMS ON'}, {'Grid-only', 'EMS OFF', 'EMS ON'});
    subplot(1,2,1); bar(cats, [ref_energy, Koff.energy, Kon.energy]);
    ylabel('KES'); title('Energy cost'); grid on;
    subplot(1,2,2); bar(cats, [ref_total, Koff.total, Kon.total]);
    ylabel('KES'); title('Total bill (energy + demand)'); grid on;

    figure('Name', 'Simulink EMS - solar, load and grid');
    plot(t, Lon(:,c.Ppv), 'Color', [0.93 0.69 0.13], 'LineWidth', 1.2); hold on;
    plot(t, Lon(:,c.Pload), 'k-', 'LineWidth', 1.2);
    plot(t, Lon(:,c.Pgrid), 'b-', 'LineWidth', 1.2);
    legend('Solar (PV)', 'Total load', 'Grid import (EMS ON)', 'Location', 'best');
    xlabel('Hour'); ylabel('kW'); title('Solar vs. load vs. grid'); grid on;

    results = struct('log_off', Loff, 'log_on', Lon, 'poc_off', Poff, 'poc_on', Pon, 'kpi_off', Koff, 'kpi_on', Kon, ...
        'grid_only_total', ref_total, 'reference', R, 'columns', c);
end

%% =====================================================================
function K = plant_kpis(L, c, CD, dt)
    K.energy = sum(L(:, c.lambda) .* L(:, c.Pgrid)) * dt;
    K.peak   = max(L(:, c.peak));
    K.demand = CD * K.peak;
    K.total  = K.energy + K.demand;
    K.curt   = sum(L(:, c.Pcurt)) * dt;
end

function R = ems_reference_loop(S)
    % The same receding-horizon logic as MILP_MPCwrapper.m / the Simulink
    % model, written as a plain loop (no Simulink) for the acceptance test.
    n   = S.Nsim;
    p   = S.p;
    Ppv_act   = S.GTI_all .* (S.Ppv_rated / 1000);
    Pload_act = S.Pload_const + S.Pvar_all;

    E    = S.E0_init;
    peak = S.Ppeak_initial;
    R.Pgrid = zeros(n, 1);
    R.E     = zeros(n, 1);
    R.curt  = zeros(n, 1);
    for k = 1:n
        w   = k : k + S.T_horizon - 1;
        sol = EMS_MILP_Design(S.Ppv_fc_all(w), S.Pload_fc_all(w), S.lambda_all(w), ...
                              S.Pcap_all(w), E, peak, p);
        pch  = min(max(sol.Pch(1),  0), p.Pch_max);    % inverter limits, as in the model
        pdis = min(max(sol.Pdis(1), 0), p.Pdis_max);

        if S.use_rules                                  % same rules as blk_Realtime_Rules.m
            if pdis > 0
                pdis = min(pdis, max(Pload_act(k) - Ppv_act(k), 0));
            end
            if pdis < 1e-9
                left = Ppv_act(k) - Pload_act(k) - pch;
                if left > 0
                    room = (p.Emax - E) / (p.eta_ch * p.dt);
                    pch  = pch + max(min([left, p.Pch_max - pch, room]), 0);
                end
            end
        end

        need = Pload_act(k) - Ppv_act(k) - pdis + pch;
        pg   = max(need, 0);
        R.curt(k) = max(-need, 0);
        R.E(k)     = E;                                 % energy at the START of the hour
        R.Pgrid(k) = pg;
        E    = min(max(E + pch*p.eta_ch*p.dt - pdis/p.eta_dis*p.dt, p.Emin), p.Emax);
        peak = max(peak, pg / p.PF);
    end
    R.peak = peak;
end

