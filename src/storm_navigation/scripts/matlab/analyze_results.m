%% analyze_results.m
% Carica il CSV prodotto da run_evaluation.py e produce tabelle/figure
% riassuntive del confronto fra local planner (TEB / DRL / ...).
%
% Uso:
%   1. Esegui run_evaluation.py su Ubuntu, ottieni /tmp/teb_results.csv
%   2. Copia il CSV in qualunque cartella accessibile dal Mac
%   3. Aggiorna 'csv_file' qui sotto e lancia lo script

clear; clc; close all;

%% Configurazione
csv_file = 'teb_results.csv';   % <-- aggiorna se il file e' altrove

%% Caricamento
T = readtable(csv_file);
disp('Dati caricati:');
disp(T);

%% Estrazione nome scenario (rimuovendo "_runN" dal label)
labels = string(T.run_label);
scenarios = regexprep(labels, '_run\d+$', '');
T.scenario = scenarios;

unique_sc = unique(T.scenario, 'stable');

%% Tabella riassuntiva: media + std per scenario
metric_cols = {'success', 'time_to_goal_s', 'path_length_m', ...
               'path_efficiency', 'collisions', 'mean_clearance_m', ...
               'smoothness_jerk_rmsd', 'recoveries_triggered'};

summary = table();
summary.scenario = unique_sc;

for i = 1:length(metric_cols)
    col = metric_cols{i};
    mean_vals = zeros(length(unique_sc), 1);
    std_vals  = zeros(length(unique_sc), 1);
    for j = 1:length(unique_sc)
        rows = T(T.scenario == unique_sc(j), :);
        vals = rows.(col);
        if iscell(vals); vals = str2double(vals); end
        vals = vals(~isnan(vals));
        if ~isempty(vals)
            mean_vals(j) = mean(vals);
            std_vals(j)  = std(vals);
        end
    end
    summary.(strcat(col, '_mean')) = mean_vals;
    summary.(strcat(col, '_std'))  = std_vals;
end

disp('--- Summary per scenario ---');
disp(summary);

%% Figure 1: success rate per scenario
figure('Name', 'Success rate');
bar(categorical(summary.scenario), summary.success_mean);
ylabel('Success rate'); ylim([0 1.1]); grid on;
title('Success rate by scenario');

%% Figure 2: tempo al goal
figure('Name', 'Time to goal');
b = bar(categorical(summary.scenario), summary.time_to_goal_s_mean);
hold on;
errorbar(b.XData, summary.time_to_goal_s_mean, summary.time_to_goal_s_std, ...
         'k.', 'LineWidth', 1.2);
ylabel('Time to goal [s]'); grid on;
title('Mean time to goal (\pm std)');

%% Figure 3: collisioni
figure('Name', 'Collisions');
bar(categorical(summary.scenario), summary.collisions_mean);
hold on;
errorbar(1:length(unique_sc), summary.collisions_mean, summary.collisions_std, ...
         'k.', 'LineWidth', 1.2);
ylabel('Number of collisions'); grid on;
title('Collisions by scenario');

%% Figure 4: efficienza path
figure('Name', 'Path efficiency');
bar(categorical(summary.scenario), summary.path_efficiency_mean);
ylabel('Path efficiency (euclid / actual)'); ylim([0 1.1]); grid on;
title('Path efficiency by scenario');

%% Salvataggio summary
writetable(summary, 'summary_teb.csv');
fprintf('\nSummary salvato in summary_teb.csv\n');
