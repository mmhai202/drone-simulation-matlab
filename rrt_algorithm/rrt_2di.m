clear, clc, tic

% Set RNG seed for repeatable result
%rng(15,"twister");
  
% Load map
map = load("./map/two_floor.mat", "omap3D");map1 = load("./map/two_floor1.mat", "omap3D");
omap = map.omap3D; % Each cell represents 1 meter
omap.FreeThreshold = omap.OccupiedThreshold;
inflate(omap, 1); % Expand obstacles by 1 m to create a safety margin

% Initialize start and goal points
startPoint = [7, 7, 3];
goalPoint  = [5, 5, 25];

%% RRT algorithm

[path, edge_start, edge_goal] = RRT(startPoint, goalPoint, omap);

%% Path smoothing

% Simplify the path
simplifiedPath = simplifyPath(path, omap);

% Increase point density
densePath = densifyPath(simplifiedPath, 20);

% Fix sharp turns
angleThreshold = 120; % Minimum angle threshold in degrees
smoothPath = fixSharpTurns(densePath, angleThreshold);

%% Plot data

omap1 = map1.omap3D;
omap1.FreeThreshold = omap1.OccupiedThreshold;
show(omap1);
view(3);
axis equal; 
grid on ;
hold on;
rotate3d on;

% Start and goal points
scatter3(startPoint(1), startPoint(2), startPoint(3), 30, "g", "filled")
scatter3(goalPoint(1), goalPoint(2), goalPoint(3), 30, "r", "filled")
text(startPoint(1), startPoint(2), startPoint(3), ' Start', 'Color', 'g', 'FontSize', 12);
text(goalPoint(1), goalPoint(2), goalPoint(3), ' Goal', 'Color', 'r', 'FontSize', 12);

% % Plot all edges from both trees
% for j = 1:size(edge_start, 1)
%     plot3([edge_start(j, 1), edge_start(j, 4)], ...
%           [edge_start(j, 2), edge_start(j, 5)], ...
%           [edge_start(j, 3), edge_start(j, 6)], 'm-', 'LineWidth', 0.5);
% end
% 
% for j = 1:size(edge_goal, 1)
%     plot3([edge_goal(j, 1), edge_goal(j, 4)], ...
%           [edge_goal(j, 2), edge_goal(j, 5)], ...
%           [edge_goal(j, 3), edge_goal(j, 6)], 'c-', 'LineWidth', 0.5);
% end

% Plot the raw path
plot3(path(:,1), path(:,2), path(:,3), 'r-', 'LineWidth', 2);

% % Plot the simplified path
% plot3(simplifiedPath(:,1), simplifiedPath(:,2), simplifiedPath(:,3), 'y-', 'LineWidth', 2);

% Plot the smoothed path
plot3(smoothPath(:,1), smoothPath(:,2), smoothPath(:,3), 'g-', 'LineWidth', 2);

%% RRT helper functions

% Main RRT function
function [path, edge_start, edge_goal] = RRT(startPoint, goalPoint, omap)
    % RRT parameters
    maxIterations = 50000;
    stepSize = 1;
    goalRadius = 2;
    sizeMap = 50;

    % Initialize the RRT for both trees
    TreeStart.nodes = startPoint;
    TreeStart.edges = [];
    TreeStart.parent = [];
    TreeGoal.nodes = goalPoint;
    TreeGoal.edges = [];
    TreeGoal.parent = [];
    
    foundPath = false;
    
    for i = 1:maxIterations
        % Sample a random point
        randomPoint = [rand()*sizeMap, rand()*sizeMap, rand()*sizeMap];
        
        % Extend from the start tree
        [TreeStart, newNodeStart] = extendRRT(TreeStart, randomPoint, stepSize, omap);
        
        % Extend from the goal tree
        [TreeGoal, newNodeGoal] = extendRRT(TreeGoal, randomPoint, stepSize, omap);
        
        if norm(newNodeStart - newNodeGoal) <= goalRadius*2 % Check whether both trees are close enough
            if checkLineCollision(newNodeStart, newNodeGoal, omap) % Check whether the nodes can be connected safely
                disp('Đã tìm thấy đường đi!');
                toc;
                foundPath = true;
                break;
            end
        end
    end
    
    if foundPath
        % Reconstruct the path from start to goal
        path = reconstructPath(TreeStart, TreeGoal, newNodeStart, newNodeGoal);
        edge_start = TreeStart.edges;
        edge_goal = TreeGoal.edges;
    else
        disp('Không thể tìm thấy đường đi.');
    end
end

% RRT expansion function
function [tree, newNode] = extendRRT(tree, randomPoint, stepSize, omap)
    % Find the nearest node in the tree
    distances = sqrt(sum((tree.nodes - randomPoint).^2, 2));
    [~, idx] = min(distances);
    nearestNode = tree.nodes(idx, :);
    
    % Compute the direction and new node
    direction = randomPoint - nearestNode;
    direction = direction / norm(direction); % Normalize
    newNode = nearestNode + stepSize * direction;

    if ~checkOccupancy(omap, newNode) % Check the new node
        if checkLineCollision(nearestNode, newNode, omap) % Check the connecting segment
            % Add the new node and update the tree
            tree.nodes = [tree.nodes; newNode];
            tree.edges = [tree.edges; nearestNode, newNode];
            tree.parent = [tree.parent; idx];
        end
    end
end

% Build a path from the two trees
function path = reconstructPath(TreeStart, TreeGoal, nodeStart, nodeGoal)
    % Backtrack through parent nodes in TreeStart
    pathStart = nodeStart;
    currentIdx = size(TreeStart.nodes, 1);
    while currentIdx > 1
        parentIdx = TreeStart.parent(currentIdx-1);
        pathStart = [TreeStart.nodes(parentIdx, :); pathStart];
        currentIdx = parentIdx;
    end
    
    % Backtrack through parent nodes in TreeGoal
    pathGoal = nodeGoal;
    currentIdx = size(TreeGoal.nodes, 1);
    while currentIdx > 1
        parentIdx = TreeGoal.parent(currentIdx-1);
        pathGoal = [pathGoal; TreeGoal.nodes(parentIdx, :)];
        currentIdx = parentIdx;
    end
    
    % Concatenate both parts of the path
    path = [pathStart; pathGoal];
end

% Check for obstacles between two points
function isFree = checkLineCollision(point1, point2, omap)
    numPoints = 20;
    linePoints = zeros(numPoints, length(point1)); % Initialize the array of intermediate points

    for i = 1:numPoints
        t = (i - 1) / (numPoints - 1); % Ratio from 0 to 1
        linePoints(i, :) = (1 - t) * point1 + t * point2; % Interpolate between the two points
    end
    
    % Check whether all sampled points are in free space
    isFree = all(~checkOccupancy(omap, linePoints));
end

%% Path helper functions

% Path simplification function
function simplifiedPath = simplifyPath(path, omap)
    simplifiedPath = path(1, :); % Start with the first point
    currentIdx = 1;

    for nextIdx = 2:size(path, 1)
        % Check whether the straight segment between currentIdx and nextIdx is valid
        if ~checkLineCollision(path(currentIdx, :), path(nextIdx, :), omap)
            % If not valid, add the previous point to the path
            simplifiedPath = [simplifiedPath; path(nextIdx-1, :)];
            currentIdx = nextIdx - 1; % Update the current point
        end
    end

    % Add the final point
    simplifiedPath = [simplifiedPath; path(end, :)];
end

function densePath = densifyPath(path, factor)
    % Increase the number of points according to the interpolation factor
    densePath = [];
    for i = 1:size(path, 1)-1
        % Get two consecutive points
        p1 = path(i, :);
        p2 = path(i+1, :);
        
        % Generate interpolated points
        interpPoints = linspace(0, 1, factor+1)' * (p2 - p1) + p1;
        
        % Skip the duplicated p2 point; it will be added at the end
        densePath = [densePath; interpPoints(1:end-1, :)];
    end
    
    % Add the final path point
    densePath = [densePath; path(end, :)];
end

function isSharp = checkSharpTurn(p1, p2, p3, angleThreshold)
    % Vectors from p1 -> p2 and p2 -> p3
    v1 = p2 - p1;
    v2 = p3 - p2;
    
    % Compute the angle between the two vectors using cosine
    cosTheta = dot(v1, v2) / (norm(v1) * norm(v2));
    angle = acosd(cosTheta); % Angle in degrees
    
    % Check whether the angle is smaller than the threshold
    isSharp = angle < angleThreshold;
end

function fixedPath = fixSharpTurns(densePath, angleThreshold)
    fixedPath = densePath;
    for i = 2:size(fixedPath, 1)-1
        % Check whether the middle point creates a sharp turn
        if checkSharpTurn(fixedPath(i-1, :), fixedPath(i, :), fixedPath(i+1, :), angleThreshold)
            % Adjust the middle point
            fixedPath(i, :) = (fixedPath(i-1, :) + fixedPath(i+1, :)) / 2;
        end
    end
end

