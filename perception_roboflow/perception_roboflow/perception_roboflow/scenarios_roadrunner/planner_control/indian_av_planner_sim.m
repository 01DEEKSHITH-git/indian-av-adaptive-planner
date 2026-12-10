function metrics = indian_av_planner_sim(scenarioID, visualize)
% INDIAN_AV_PLANNER_SIM Runs closed-loop risk-aware path planning & control.

scenario = build_indian_scenarios(scenarioID);
ego = scenario.Actors(1);

% Simulation parameters
dt = scenario.SampleTime;
egoPose = [ego.Position(1), ego.Position(2), 0]; % [x, y, yaw]
egoSpeed = 10.0; % m/s
maxAccel = 3.0;
maxBrake = -6.5;

collisions = 0;
latencies = [];
yHistory = [];
stateLog = {};

if visualize
    fig = figure('Name', sprintf('Indian AV Closed-Loop - Scenario %d', scenarioID));
end

while advance(scenario)
    tStart = tic;
    
    % 1. Gather ground-truth/fused obstacle detections relative to Ego
    actors = scenario.Actors(2:end);
    minTTC = inf;
    targetLateralOffset = 0.0; % Centerline default
    activeObstacleDetected = false;
    
    for i = 1:numel(actors)
        obs = actors(i);
        dx = obs.Position(1) - egoPose(1);
        dy = obs.Position(2) - egoPose(2);
        dist = hypot(dx, dy);
        
        % Class-specific safety inflation radii (Phase 4)
        switch obs.ClassID
            case {4, 8} % Pedestrian, Cattle
                safetyRadius = 2.5;
            case {2, 3} % Auto-rickshaw, Two-wheeler
                safetyRadius = 1.8;
            otherwise   % Pothole, Pushcart, Barricade, Truck
                safetyRadius = 1.3;
        end
        
        % Collision check
        if abs(dx) < (obs.Length/2 + 2.2) && abs(dy) < (obs.Width/2 + 0.9)
            collisions = collisions + 1;
        end
        
        % Forward corridor check (lookahead 35m)
        if dx > 0 && dx < 35 && abs(dy) < (safetyRadius + 1.0)
            activeObstacleDetected = true;
            relSpeed = max(egoSpeed - obs.Velocity(1), 0.5);
            ttc = dx / relSpeed;
            minTTC = min(minTTC, ttc);
            
            % Compute lateral nudge away from obstacle side
            if dy >= 0
                targetLateralOffset = max(-2.2, dy - safetyRadius - 0.8);
            else
                targetLateralOffset = min(2.2, dy + safetyRadius + 0.8);
            end
        end
    end
    
    % 2. Behavioral Decision State Machine (Stateflow Logic)
    if minTTC < 1.8
        state = 'EMERGENCY_BRAKE';
        desiredSpeed = 0.0;
        targetLateralOffset = 0.0;
    elseif minTTC >= 1.8 && minTTC <= 3.5
        state = 'YIELD_OR_CREEP';
        desiredSpeed = 3.5; % Creep speed
    elseif activeObstacleDetected
        state = 'NUDGE_OVERTAKE';
        desiredSpeed = 8.0;
    else
        state = 'CRUISE';
        desiredSpeed = 11.0;
        targetLateralOffset = 0.0;
    end
    
    % 3. Kinematic Bicycle Tracking & Speed Control
    accel = max(maxBrake, min(maxAccel, 2.0 * (desiredSpeed - egoSpeed)));
    egoSpeed = max(0, egoSpeed + accel * dt);
    
    latError = targetLateralOffset - egoPose(2);
    desiredYaw = atan2(latError, 8.0); % Lookahead 8m
    egoPose(3) = egoPose(3) + 2.5 * (desiredYaw - egoPose(3)) * dt;
    egoPose(1) = egoPose(1) + egoSpeed * cos(egoPose(3)) * dt;
    egoPose(2) = egoPose(2) + egoSpeed * sin(egoPose(3)) * dt;
    
    % Update actor pose in scenario
    ego.Position = [egoPose(1), egoPose(2), 0];
    ego.Yaw = rad2deg(egoPose(3));
    
    latencies(end+1) = toc(tStart) * 1000; % ms
    yHistory(end+1) = egoPose(2);
    stateLog{end+1} = state;
    
    if visualize && mod(round(scenario.SimulationTime/dt), 2) == 0
        clf(fig); hold on; grid on;
        plot([0 160], [3.2 3.2], 'k--', 'LineWidth', 1.5);
        plot([0 160], [-3.2 -3.2], 'k--', 'LineWidth', 1.5);
        rectangle('Position', [egoPose(1)-2.2, egoPose(2)-0.9, 4.4, 1.8], 'FaceColor', [0 0.45 0.74]);
        for i = 1:numel(actors)
            o = actors(i);
            rectangle('Position', [o.Position(1)-o.Length/2, o.Position(2)-o.Width/2, o.Length, o.Width], 'FaceColor', [0.85 0.33 0.1]);
        end
        xlim([egoPose(1)-15, egoPose(1)+45]); ylim([-6 6]);
        title(sprintf('Scenario %d | State: %s | Speed: %.1f m/s', scenarioID, state, egoSpeed));
        drawnow;
    end
end

% Compute evaluation metrics
latJerk = mean(abs(diff(yHistory, 3))) / (dt^3);
metrics = struct( ...
    'Scenario', scenarioID, ...
    'Collisions', collisions, ...
    'MeanLatency_ms', mean(latencies), ...
    'MeanLatJerk', latJerk, ...
    'Completed', egoPose(1) > 40 && collisions == 0);
end
