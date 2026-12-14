function Pcmd_out = blk_Realtime_Rules(Pcmd, Ppv_avail, Pconst, Pvar, E, ems_enable, rtvec)
% BLK_REALTIME_RULES  Real-time correction between the MILP command and the battery.
%
% The MILP plans from FORECASTS (8 % noise), so its hourly command can
% waste solar that the real plant could have used. This block looks at the
% ACTUAL PV and load of the current hour and applies two rules (the same
% two rules as in MILP_MPCwrapper.m):
%   1) never discharge more than the actual net load needs
%      (no discharging into PV that is curtailed anyway)
%   2) if real PV is still left over, charge the battery with it, limited
%      by the inverter power and by the free energy room
%
% INPUTS
%   Pcmd      MILP command, kW, positive = discharge, negative = charge
%   Ppv_avail actual available PV power (kW)
%   Pconst    constant load (kW)
%   Pvar      variable load (kW)
%   E         battery energy at the START of the hour (kWh), from the unit delay
%   ems_enable 1 = EMS on. With the EMS off the battery must stay idle, so the
%             command passes through unchanged (0)
%   rtvec     [Pch_max, Emax, eta_ch, dt, use_realtime_rules]
%
% OUTPUT
%   Pcmd_out  corrected command, same sign convention as Pcmd

    Pch_max   = rtvec(1);
    Emax      = rtvec(2);
    eta_ch    = rtvec(3);
    dt        = rtvec(4);
    use_rules = rtvec(5);

    Pcmd_out = Pcmd;
    if ems_enable > 0.5 && use_rules > 0.5
        Pdis  = max(Pcmd, 0);
        Pch   = max(-Pcmd, 0);
        Pload = Pconst + Pvar;

        if Pdis > 0
            Pdis = min(Pdis, max(Pload - Ppv_avail, 0));          % rule 1
        end
        if Pdis < 1e-9
            left = Ppv_avail - Pload - Pch;                        % PV still unused
            if left > 0
                room = (Emax - E) / (eta_ch * dt);                 % free energy room as charge power
                Pch  = Pch + max(min(min(left, Pch_max - Pch), room), 0);   % rule 2
            end
        end
        Pcmd_out = Pdis - Pch;
    end
end
