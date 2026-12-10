function scenario = build_indian_scenarios(scenarioID)
% BUILD_INDIAN_SCENARIOS Creates drivingScenario objects for Indian road tests.
% scenarioID: 1=Pothole/Unmarked, 2=Unsignalized Junction, 3=Truck Overtake,
%             4=Dense Market, 5=Sudden Cattle Crossing

scenario = drivingScenario('SampleTime', 0.05, 'StopTime', 20);

switch scenarioID
    case 1 % Scenario 1: Unmarked Village Road + Potholes
        roadCenters = [0 0 0; 50 2 0; 100 -3 0; 160 0 0];
        road(scenario, roadCenters, 'Lanes', lanespec(1, 'Width', 6.5)); % Single unmarked corridor
        
        ego = vehicle(scenario, 'ClassID', 1, 'Position', [5 0 0], 'Name', 'Ego');
        trajectory(ego, [5 0 0; 155 0 0], 11);
        
        % Static Pothole & Barricade obstacles (ClassID 6 & 7)
        actor(scenario, 'ClassID', 6, 'Length', 1.5, 'Width', 1.5, 'Height', 0.1, ...
            'Position', [55 -0.8 0], 'Name', 'Pothole_1');
        actor(scenario, 'ClassID', 7, 'Length', 0.8, 'Width', 2.0, 'Height', 1.0, ...
            'Position', [105 1.2 0], 'Name', 'Barricade_1');

    case 2 % Scenario 2: Busy Unsignalized 4-Way Urban Intersection
        road(scenario, [-60 0 0; 60 0 0], 'Lanes', lanespec(2, 'Width', 3.5));
        road(scenario, [0 -60 0; 0 60 0], 'Lanes', lanespec(2, 'Width', 3.5));
        
        ego = vehicle(scenario, 'ClassID', 1, 'Position', [-50 -1.75 0], 'Name', 'Ego');
        trajectory(ego, [-50 -1.75 0; 55 -1.75 0], 9);
        
        % Cross-traffic Auto-Rickshaw (ClassID 2) & Weaving Two-Wheeler (ClassID 3)
        auto = vehicle(scenario, 'ClassID', 2, 'Length', 2.6, 'Width', 1.4, 'Position', [1.75 -35 0]);
        trajectory(auto, [1.75 -35 0; 1.75 35 0], 7.5);
        
        bike = vehicle(scenario, 'ClassID', 3, 'Length', 1.9, 'Width', 0.8, 'Position', [-1.75 30 0]);
        trajectory(bike, [-1.75 30 0; -0.5 0 0; -1.75 -30 0], 8.5);

    case 3 % Scenario 3: Arterial Merge Around Slow-Moving Truck
        road(scenario, [0 0 0; 180 0 0], 'Lanes', lanespec(2, 'Width', 3.6));
        ego = vehicle(scenario, 'ClassID', 1, 'Position', [5 -1.8 0], 'Name', 'Ego');
        trajectory(ego, [5 -1.8 0; 175 -1.8 0], 12);
        
        truck = vehicle(scenario, 'ClassID', 4, 'Length', 7.5, 'Width', 2.4, 'Position', [45 -1.8 0]);
        trajectory(truck, [45 -1.8 0; 175 -1.8 0], 4.0); % Slow truck

    case 4 % Scenario 4: Dense Market Stretch (Pushcarts + Pedestrians)
        road(scenario, [0 0 0; 140 0 0], 'Lanes', lanespec(1, 'Width', 7.0));
        ego = vehicle(scenario, 'ClassID', 1, 'Position', [5 0 0], 'Name', 'Ego');
        trajectory(ego, [5 0 0; 135 0 0], 8);
        
        % Parked Pushcarts (ClassID 5) & Stepping Pedestrians (ClassID 4)
        actor(scenario, 'ClassID', 5, 'Length', 2.2, 'Width', 1.3, 'Height', 1.5, 'Position', [45 -2.3 0]);
        actor(scenario, 'ClassID', 5, 'Length', 2.2, 'Width', 1.3, 'Height', 1.5, 'Position', [85 2.3 0]);
        
        ped = actor(scenario, 'ClassID', 4, 'Length', 0.5, 'Width', 0.5, 'Height', 1.7, 'Position', [65 -3.2 0]);
        trajectory(ped, [65 -3.2 0; 65 -1.1 0; 65 -3.0 0], 1.4);

    case 5 % Scenario 5: Sudden Cattle Crossing on Village Road
        road(scenario, [0 0 0; 150 0 0], 'Lanes', lanespec(1, 'Width', 6.5));
        ego = vehicle(scenario, 'ClassID', 1, 'Position', [5 0 0], 'Name', 'Ego');
        trajectory(ego, [5 0 0; 145 0 0], 11);
        
        % Cattle (ClassID 8) crossing road when ego approaches
        cow = actor(scenario, 'ClassID', 8, 'Length', 2.0, 'Width', 0.9, 'Height', 1.4, 'Position', [70 -3.5 0]);
        trajectory(cow, [70 -3.5 0; 70 0.2 0; 70 3.5 0], 1.2);
end
end
