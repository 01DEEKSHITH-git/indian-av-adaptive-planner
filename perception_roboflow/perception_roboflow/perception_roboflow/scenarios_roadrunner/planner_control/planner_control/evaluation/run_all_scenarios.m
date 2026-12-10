% RUN_ALL_SCENARIOS Executes all 5 Indian AV scenarios and generates metrics plots.
addpath('../scenarios_roadrunner', '../planner_control');
if ~exist('metrics_plots', 'dir'), mkdir('metrics_plots'); end

results = [];
for id = 1:5
    fprintf('Running Scenario %d...\n', id);
    m = indian_av_planner_sim(id, false);
    results = [results; m]; %#ok<AGROW>
end

T = struct2table(results);
disp(T);
writetable(T, 'metrics_plots/benchmark_results.csv');

% Plot Replanning Latency & Jerk Comparison
figure('Visible', 'off');
subplot(2,1,1);
bar(T.Scenario, T.MeanLatency_ms);
ylabel('Mean Latency (ms)'); title('Closed-Loop Replanning Latency Across Scenarios'); grid on;

subplot(2,1,2);
bar(T.Scenario, T.MeanLatJerk);
ylabel('Lateral Jerk (m/s^3)'); xlabel('Scenario ID'); title('Trajectory Smoothness'); grid on;

saveas(gcf, 'metrics_plots/evaluation_summary.png');
fprintf('Saved benchmark results and plots to evaluation/metrics_plots/\n');
