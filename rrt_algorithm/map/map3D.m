clear;
clc;

rng(3,"twister");

omap3D = occupancyMap3D;
mapWidth = 50;
mapLength = 50;

numberOfObstacles = 10;

obstacleNumber = 1;
while obstacleNumber <= numberOfObstacles
    width = randi([1 15],1);                                       
    length = randi([1 15],1);                
    height = randi([1 30],1);
    xPosition = randi([0 mapWidth-width],1);
    yPosition = randi([0 mapLength-length],1);
    
    [xObstacle,yObstacle,zObstacle] = meshgrid(xPosition:xPosition+width,yPosition:yPosition+length,0:height);
    xyzObstacles = [xObstacle(:) yObstacle(:) zObstacle(:)];
    
    checkIntersection = false;
    for i = 1:size(xyzObstacles,1)
        if checkOccupancy(omap3D,xyzObstacles(i,:)) == 1
            checkIntersection = true;
            break
        end
    end
    if checkIntersection
        continue
    end
    
    setOccupancy(omap3D,xyzObstacles,1)
    
    obstacleNumber = obstacleNumber + 1;
end

[xGround,yGround,zGround] = meshgrid(0:mapWidth,0:mapLength,0);
xyzGround = [xGround(:) yGround(:) zGround(:)];
setOccupancy(omap3D,xyzGround,1);

figure("Name","3D Occupancy Map");
show(omap3D);
save('map_bao_3.mat', 'omap3D');
rotate3d on;