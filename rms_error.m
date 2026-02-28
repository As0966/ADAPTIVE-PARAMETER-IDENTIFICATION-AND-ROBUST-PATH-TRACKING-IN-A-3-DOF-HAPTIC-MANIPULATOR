%% Script: RMS_Analysis_and_Export.m
clear; clc;

% Define the file to analyze
filename = 'e_RC2.mat'; 
controller_name = 'RC2'; % Change this to 'Robust' or 'Adaptive' accordingly

if exist(filename, 'file')
    data_struct = load(filename);
    fields = fieldnames(data_struct);
    data = data_struct.(fields{1}); 
else
    error('File not found.');
end

% Data Extraction (Assuming Row 1 = Time or Col 1 = Time based on your 'ans' structure)
% If shape is [N x 4], time is data(:,1). If shape is [4 x N], time is data(1,:).
[rows, cols] = size(data);
if rows > cols
    time = data(:,1);
    errors = data(:,2:4);
else
    time = data(1,:)';
    errors = data(2:4,:)';
end

% Filter: Skip first 1 second
start_idx = find(time >= 1.0, 1);
e_clean = errors(start_idx:end, :);

% Calculate RMS
rms_vals = sqrt(mean(e_clean.^2));
total_rms = sqrt(mean(e_clean(:).^2));

%% EXPORT TO EXCEL (CSV)
table_data = table({'Joint 1'; 'Joint 2'; 'Joint 3'; 'Total'}, ...
    [rms_vals(1); rms_vals(2); rms_vals(3); total_rms], ...
    'VariableNames', {'Component', 'RMS_Error'});
writetable(table_data, [controller_name, '_Results.csv']);

%% EXPORT TO LATEX
fprintf('\n--- Copy/Paste into LaTeX ---\n');
fprintf('\\begin{tabular}{|l|c|}\n\\hline\n');
fprintf('Component & RMS Error (rad) \\\\ \\hline\n');
fprintf('Joint 1 & %.6f \\\\ \n', rms_vals(1));
fprintf('Joint 2 & %.6f \\\\ \n', rms_vals(2));
fprintf('Joint 3 & %.6f \\\\ \\hline\n', rms_vals(3));
fprintf('\\textbf{Total} & \\textbf{%.6f} \\\\ \\hline\n', total_rms);
fprintf('\\end{tabular}\n\n');