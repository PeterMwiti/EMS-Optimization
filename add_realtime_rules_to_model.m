function add_realtime_rules_to_model(mdl)
% ADD_REALTIME_RULES_TO_MODEL  Patches your EXISTING EMS_Microgrid_System.slx
% (keeps your layout) so that it contains the real-time rules of the MATLAB version.
%
%   add_realtime_rules_to_model                      % model EMS_Microgrid_System
%   add_realtime_rules_to_model('MyModelName')
%
% What it changes (nothing else is touched):
%   1. Irradiance_Profiles/IP_gain : Gain is set to  Ppv_rated/1000.
%      (In the file you sent, this gain was "GTI_all", the whole irradiance
%      vector, which turns the PV power into a 95-element vector.)
%   2. Energy_Storage_System : a Goto tag "Ebatt" is added on the output of
%      ES_Energy_State (battery energy at the start of the hour), and the
%      From block ES_cmd now reads the tag "PcmdRT" instead of "Pcmd".
%   3. A new subsystem "Realtime_Rules" (MATLAB Function blk_Realtime_Rules)
%      takes Pcmd, PpvAvail, Pconst, loadFluc, Ebatt, EMSenable and sends the
%      corrected command on the tag "PcmdRT".
%
% A backup copy of the model is written first. The script can be run again.

    if nargin < 1, mdl = 'EMS_Microgrid_System'; end
    here  = fileparts(mfilename('fullpath'));
    addpath(here);
    mfile = fullfile(here, [mdl, '.slx']);
    if ~exist(mfile, 'file')
        error('add_realtime_rules:nomodel', 'Cannot find %s - put it in the same folder as this script.', mfile);
    end

    evalin('base', 'init_EMS_Simulink;');               % model callbacks and block parameters read these
    backup = fullfile(here, [mdl, '_backup_before_realtime_rules.slx']);
    if ~exist(backup, 'file'), copyfile(mfile, backup); fprintf('Backup written: %s\n', backup); end

    if bdIsLoaded(mdl), close_system(mdl, 0); end
    load_system(mfile);

    %% ---- locate what we need ----
    es = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem', 'Name', 'Energy_Storage_System');
    ip = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem', 'Name', 'Irradiance_Profiles');
    if isempty(es), error('add_realtime_rules:noES', 'Subsystem "Energy_Storage_System" not found at the top level.'); end
    es = es{1};
    need = {'ES_cmd', 'ES_Energy_State'};
    for i = 1:numel(need)
        if isempty(find_system(es, 'SearchDepth', 1, 'Name', need{i}))
            error('add_realtime_rules:noBlock', 'Block "%s" not found inside Energy_Storage_System (was it renamed?).', need{i});
        end
    end

    %% ---- 1. irradiance gain ----
    if ~isempty(ip)
        g = [ip{1}, '/IP_gain'];
        try
            old = get_param(g, 'Gain');
            if ~strcmp(old, 'Ppv_rated/1000')
                set_param(g, 'Gain', 'Ppv_rated/1000');
                fprintf('Irradiance_Profiles/IP_gain: Gain "%s" -> "Ppv_rated/1000"\n', old);
            end
        catch
            fprintf('NOTE: could not read Irradiance_Profiles/IP_gain - check by hand that its gain is Ppv_rated/1000.\n');
        end
    end

    %% ---- 2. battery energy tag + re-tag the command input ----
    if isempty(find_system(es, 'SearchDepth', 1, 'Name', 'ES_tag_E'))
        p = get_param([es, '/ES_Energy_State'], 'Position');
        add_block('simulink/Signal Routing/Goto', [es, '/ES_tag_E'], 'GotoTag', 'Ebatt', ...
            'TagVisibility', 'global', 'Position', [p(3)+120, p(2)-70, p(3)+230, p(2)-40]);
        add_line(es, 'ES_Energy_State/1', 'ES_tag_E/1', 'autorouting', 'on');
    end
    set_param([es, '/ES_cmd'], 'GotoTag', 'PcmdRT');

    %% ---- 3. the Realtime_Rules subsystem ----
    ps = get_param(es, 'Position');
    rr = [mdl, '/Realtime_Rules'];
    if ~isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'Realtime_Rules'))
        delete_block(rr);
    end
    add_block('built-in/Subsystem', rr, 'Position', [ps(1)-330, ps(2), ps(1)-130, ps(2)+90], ...
        'BackgroundColor', 'orange');
    Simulink.SubSystem.deleteContents(rr);

    froms = {'RT_cmd', 'Pcmd'; 'RT_pv', 'PpvAvail'; 'RT_pc', 'Pconst'; 'RT_pvar', 'loadFluc'; ...
             'RT_E', 'Ebatt'; 'RT_en', 'EMSenable'};
    for i = 1:size(froms, 1)
        add_block('simulink/Signal Routing/From', [rr, '/', froms{i,1}], 'GotoTag', froms{i,2}, ...
            'Position', [30, 30 + 60*(i-1), 140, 60 + 60*(i-1)]);
    end
    add_block('simulink/Sources/Constant', [rr, '/RT_vec'], 'Value', 'rtvec', ...
        'Position', [30, 30 + 60*6, 140, 60 + 60*6]);

    fb = [rr, '/RT_Rules'];
    add_block('simulink/User-Defined Functions/MATLAB Function', fb, 'Position', [260, 120, 400, 320]);
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', fb);
    if isempty(ch), error('add_realtime_rules:nochart', 'Could not access the MATLAB Function block.'); end
    ch.Script = fileread(fullfile(here, 'blk_Realtime_Rules.m'));

    add_block('simulink/Signal Routing/Goto', [rr, '/RT_tag'], 'GotoTag', 'PcmdRT', ...
        'TagVisibility', 'global', 'Position', [470, 200, 580, 240]);

    srcs = {'RT_cmd', 'RT_pv', 'RT_pc', 'RT_pvar', 'RT_E', 'RT_en', 'RT_vec'};
    for i = 1:numel(srcs)
        add_line(rr, [srcs{i}, '/1'], sprintf('RT_Rules/%d', i), 'autorouting', 'on');
    end
    add_line(rr, 'RT_Rules/1', 'RT_tag/1', 'autorouting', 'on');

    %% ---- check and save ----
    try
        set_param(mdl, 'SimulationCommand', 'update');
        fprintf('Model update (compile) finished without errors.\n');
    catch ME
        fprintf(['Model update reported:\n  %s\n(If this only mentions missing Specialized Power Systems blocks, ' ...
                 'that is the R2026a library issue, not this patch.)\n'], ME.message);
    end
    save_system(mdl, mfile);
    fprintf('Saved %s\n', mfile);
end
