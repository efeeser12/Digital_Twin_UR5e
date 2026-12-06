%% Runs the main pipeline for one scenario
% scenario "A": compact cell, "B": wide cell (far place point)
% The test scripts (week5, week6, week7) need cell_check first and can be
% run on their own.
clearvars; clc;
addpath(genpath(pwd));
scenario = "A";

cell_check                 % task points          -> data/task_points_<scenario>.mat
week8_trajectory_test      % operations           -> data/operations_<scenario>.mat
week9_electrical           % reference cycle energy
run_all                    % 108 candidates       -> catalog/catalog_v2_<scenario>.csv
week10_summary             % feasibility + time-energy plot
