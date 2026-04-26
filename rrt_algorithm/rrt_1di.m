clear; clc, tic

% Set RNG seed for repeatable result
rng(2,"twister");

% Load map
mapData = load("map3D.mat", "omap3D");
omap = mapData.omap3D;
omap.FreeThreshold = omap.OccupiedThreshold;
startPoint = [2, 25, 5];
goalPoint = [48, 25, 5];

% RRT parameters
maxIterations = 50000; % Maximum number of iterations
stepSize = 1; % Step size for tree expansion
goalRadius = 2; % Goal radius

% Initialize the RRT
nodes = startPoint; % Array storing RRT nodes
edges = []; % Array storing RRT edges
parent = []; % Array storing parent nodes

foundGoal = false; % Flag indicating whether the goal was reached
goalNode = 0; % Store the goal node index

for i = 1:maxIterations
    % Sample a random point
    randomPoint = [rand()*50, rand()*50, rand()*50];
    
    % Find the nearest node in the RRT
    distances = sqrt(sum((nodes - randomPoint).^2, 2));
    [~, idx] = min(distances);
    nearestNode = nodes(idx, :);
    
    % Compute the direction and new node
    direction = randomPoint - nearestNode;
    direction = direction / norm(direction); % Normalize
    newNode = nearestNode + stepSize * direction;

    % Check whether the new node is in free space
    if ~checkOccupancy(omap, newNode)
        % Add the new node and edge
        nodes = [nodes; newNode];
        edges = [edges; nearestNode, newNode];
        parent = [parent; idx]; % Store the parent node index
        
        % Check whether the goal is within the goal region
        if norm(newNode - goalPoint) <= goalRadius
            disp('Đã tìm thấy đích!');
            toc
            foundGoal = true;
            goalNodeIdx = size(nodes, 1); % Store the final node index
            break;
        end
    end
end

% Check whether the goal was found
if ~foundGoal
    disp('Không thể tìm thấy đường đi đến đích.');
else
    % Backtrack through the parent nodes to reconstruct the path
    path = goalPoint;
    currentNodeIdx = goalNodeIdx;

    while norm(nodes(currentNodeIdx, :) - startPoint) > stepSize
        % Get the parent node index
        parentIdx = parent(currentNodeIdx-1);

        % Add the parent node to the path
        path = [nodes(parentIdx, :); path];

        % Move to the parent node
        currentNodeIdx = parentIdx;
    end

    % Add the start point to the path
    path = [startPoint; path];

    % First smoothing pass
    numSmoothPoints1 = size(path, 1) / 5;
    t1 = linspace(1, size(path, 1), numSmoothPoints1);
    smoothPath1 = spline(1:size(path, 1), path', t1); 
    
    % Second smoothing pass
    numSmoothPoints2 = size(path, 1);
    t2 = linspace(1, size(path, 1), numSmoothPoints2);
    smoothPath2 = spline(t1, smoothPath1, t2); 
    
    show(omap);
    view(3);
    axis equal; 
    grid on ;
    hold on;
    rotate3d on;

    % Plot all edges after the algorithm finishes
    for j = 1:size(edges, 1)
        plot3([edges(j, 1), edges(j, 4)], ...
              [edges(j, 2), edges(j, 5)], ...
              [edges(j, 3), edges(j, 6)], 'b-', 'LineWidth', 1);
    end
    
    scatter3(startPoint(1), startPoint(2), startPoint(3), 30, "g", "filled", 'DisplayName', 'start')
    scatter3(goalPoint(1), goalPoint(2), goalPoint(3), 30, "r", "filled", 'DisplayName', 'stop')
    text(startPoint(1), startPoint(2), startPoint(3), ' Start', 'Color', 'g', 'FontSize', 12);
    text(goalPoint(1), goalPoint(2), goalPoint(3), ' Goal', 'Color', 'r', 'FontSize', 12);
    
    plot3(smoothPath1(1,:), smoothPath1(2,:), smoothPath1(3,:), 'b-', 'LineWidth', 2, 'DisplayName', 'smooth-1');
    plot3(smoothPath2(1,:), smoothPath2(2,:), smoothPath2(3,:), 'g-', 'LineWidth', 2, 'DisplayName', 'smooth-2');
    plot3(path(:,1), path(:,2), path(:,3), 'r-', 'LineWidth', 2, 'DisplayName', 'rrt-path');
end

% Save path
% save('path.mat', 'smoothPath2');
