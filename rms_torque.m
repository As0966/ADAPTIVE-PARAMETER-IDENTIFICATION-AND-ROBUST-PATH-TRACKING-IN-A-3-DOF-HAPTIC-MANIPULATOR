%% Script: Torque_RMS_Analysis.m
clear; clc;

% Define the file to analyze (Update with your saved torque data file)
filename = 'taurc.mat'; 
controller_name = 'rc2'; 

if exist(filename, 'file')
    data_struct = load(filename);
    fields = fieldnames(data_struct);
    data = data_struct.(fields{1}); 
else
    error('File not found.');
end

% Data Extraction: Time and Joint Torques (T1, T2, T3)
[rows, cols] = size(data);
if rows > cols
    time = data(:,1);
    torques = data(:,2:4);
else
    time = data(1,:)';
    torques = data(2:4,:)';
end

% Filter: Skip first 2 seconds (Start after disturbance is fully active)
start_idx = find(time >= 2.0, 1);
tau_clean = torques(start_idx:end, :);

% Calculate RMS Torque (Effort)
rms_tau = sqrt(mean(tau_clean.^2));

% Calculate Peak Torque (Maximum absolute value)
max_tau = max(abs(tau_clean));

%% EXPORT TO EXCEL (CSV)
table_data = table({'Joint 1'; 'Joint 2'; 'Joint 3'}, ...
    [rms_tau(1); rms_tau(2); rms_tau(3)], ...
    [max_tau(1); max_tau(2); max_tau(3)], ...
    'VariableNames', {'Component', 'RMS_Torque_Nm', 'Max_Torque_Nm'});

writetable(table_data, [controller_name, '_Torque_Results.csv']);

%% EXPORT TO LATEX
fprintf('\n--- Copy/Paste into LaTeX ---\n');
fprintf('\\begin{table}[h]\n\\centering\n');
fprintf('\\begin{tabular}{|l|c|c|}\n\\hline\n');
fprintf('Component & RMS Torque (N\\cdot m) & Max Torque (N\\cdot m) \\\\ \\hline\n');
fprintf('Joint 1 & %.6f & %.6f \\\\ \n', rms_tau(1), max_tau(1));
fprintf('Joint 2 & %.6f & %.6f \\\\ \n', rms_tau(2), max_tau(2));
fprintf('Joint 3 & %.6f & %.6f \\\\ \\hline\n', rms_tau(3), max_tau(3));
fprintf('\\end{tabular}\n');
fprintf('\\caption{Actuator Effort Analysis for %s}\n', controller_name);
fprintf('\\end{table}\n\n');