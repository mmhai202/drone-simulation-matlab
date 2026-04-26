clear;
clc;
rng(0);

% Map dimensions
mapWidth = 50; 
mapLength = 50;
mapHeight = 20;

% Create a 3D occupancy map
omap3D = occupancyMap3D;

% Build the outer walls
[xOuterWall, yOuterWall, zOuterWall] = meshgrid(0:mapWidth, [0, mapLength], 0:mapHeight); % Outer wall along X
xyzOuterWallX = [xOuterWall(:), yOuterWall(:), zOuterWall(:)];

[xOuterWall, yOuterWall, zOuterWall] = meshgrid([0, mapWidth], 0:mapLength, 0:mapHeight); % Outer wall along Y
xyzOuterWallY = [xOuterWall(:), yOuterWall(:), zOuterWall(:)];

% Add the outer walls to the map
setOccupancy(omap3D, xyzOuterWallX, 1);
setOccupancy(omap3D, xyzOuterWallY, 1);

% Split the maze into grid cells
gridSize = 15; % Size of each grid cell
numRoomsX = mapWidth / gridSize; % Number of cells along X
numRoomsY = mapLength / gridSize; % Number of cells along Y

% Create random room divider walls
for x = 1:numRoomsX
    for y = 1:numRoomsY
        % Lower-left corner of each cell
        xStart = (x-1) * gridSize;
        yStart = (y-1) * gridSize;

        % Randomly create right and top walls
        if rand > 0.3
            % Right wall
            [xWall, yWall, zWall] = meshgrid(xStart+gridSize, yStart:yStart+gridSize, 0:mapHeight);
            xyzWall = [xWall(:), yWall(:), zWall(:)];
            setOccupancy(omap3D, xyzWall, 1);
        end

        if rand > 0.3
            % Top wall
            [xWall, yWall, zWall] = meshgrid(xStart:xStart+gridSize, yStart+gridSize, 0:mapHeight);
            xyzWall = [xWall(:), yWall(:), zWall(:)];
            setOccupancy(omap3D, xyzWall, 1);
        end
    end
end

[x1, y1, z1] = meshgrid(15, 36:41, 0:10);
xyz1 = [x1(:), y1(:), z1(:)];
setOccupancy(omap3D, xyz1, 0);

[x2, y2, z2] = meshgrid(36:41, 15, 0:10);
xyz2 = [x2(:), y2(:), z2(:)];
setOccupancy(omap3D, xyz2, 0);

% [x3, y3, z3] = meshgrid(22:27, 15, 0:10);
% xyz3 = [x3(:), y3(:), z3(:)];
% setOccupancy(omap3D, xyz3, 0);

[x4, y4, z4] = meshgrid(6:11, 15, 0:10);
xyz4 = [x4(:), y4(:), z4(:)];
setOccupancy(omap3D, xyz4, 0);

[x5, y5, z5] = meshgrid(23:28, 30, 10:15);
xyz5 = [x5(:), y5(:), z5(:)];
setOccupancy(omap3D, xyz5, 0);

% Create the floor
[xGround, yGround, zGround] = meshgrid(0:mapWidth, 0:mapLength, 0);
xyzGround = [xGround(:), yGround(:), zGround(:)];
setOccupancy(omap3D, xyzGround, 1);

% Create the ceiling
[xCeiling, yCeiling, zCeiling] = meshgrid(0:mapWidth, 0:mapLength, mapHeight);
xyzCeiling = [xCeiling(:), yCeiling(:), zCeiling(:)];
setOccupancy(omap3D, xyzCeiling, 1);

% Display the map
figure("Name", "3D Occupancy Map - Maze with Rooms");
show(omap3D);
rotate3d on;

save('home_map.mat', 'omap3D');
