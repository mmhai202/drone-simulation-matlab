 function p = rrt_function(startPoint, goalPoint)

    % Set RNG seed for repeatable result
    rng(2,"twister");
    
    % Load map
    mapData = load("map3D.mat", "omap3D");
    omap = mapData.omap3D;
    omap.FreeThreshold = omap.OccupiedThreshold;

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
                foundGoal = true;
                goalNodeIdx = size(nodes, 1); % Store the final node index
                break;
            end
        end
    end
    
    % Check whether the goal was found
    if ~foundGoal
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

    end
    
    % First smoothing pass
    numSmoothPoints1 = size(path, 1) / 8;
    t1 = linspace(1, size(path, 1), numSmoothPoints1);
    smoothPath1 = spline(1:size(path, 1), path', t1); 
    
    % Second smoothing pass
    numSmoothPoints2 = size(path, 1);
    t2 = linspace(1, size(path, 1), numSmoothPoints2);
    smoothPath2 = spline(t1, smoothPath1, t2); 

    p = smoothPath2;
end
