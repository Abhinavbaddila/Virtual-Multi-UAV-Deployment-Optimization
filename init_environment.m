function [env, params] = init_environment(params)
% Creates ground users, obstacles, and initial UAV positions
% env will contain:
% - users: Mx2 positions [x,y] at z=0
% - obstacles: struct array with fields minCorner [x,y,z] and maxCorner [x,y,z]
% - UAV_init: Nx3 initial positions

M = params.M;
area = params.area;

% Generate ground users uniformly
users = [rand(M,1)*(area(1,2)-area(1,1)) + area(1,1), ...
         rand(M,1)*(area(2,2)-area(2,1)) + area(2,1)];

% Create some 3D obstacles (axis-aligned boxes)
% Add 4-6 random rectangular buildings
numObs = 5;
obstacles = struct('minC',{}, 'maxC',{});
for k=1:numObs
    w = 40 + 80*rand; h = 40 + 80*rand;
    x0 = area(1,1) + (area(1,2)-area(1,1)-w)*rand;
    y0 = area(2,1) + (area(2,2)-area(2,1)-h)*rand;
    z0 = 0;
    height = 30 + 150*rand; % building height
    obstacles(k).minC = [x0, y0, z0];
    obstacles(k).maxC = [x0+w, y0+h, z0+height];
end

% Initialize UAV positions: spread in the area at random safe altitudes
N = params.N;
UAV_init = zeros(N,3);
for i=1:N
    safe = false;
    attempts = 0;
    while ~safe && attempts < 500
        x = area(1,1) + rand*(area(1,2)-area(1,1));
        y = area(2,1) + rand*(area(2,2)-area(2,1));
        z = params.zmin + rand*(params.zmax - params.zmin);
        % Check not inside obstacle (i.e., above obstacle top or outside footprint)
        inside = false;
        for o=1:length(obstacles)
            minC = obstacles(o).minC; maxC = obstacles(o).maxC;
            if x>=minC(1) && x<=maxC(1) && y>=minC(2) && y<=maxC(2) && z<=maxC(3)
                inside = true; break;
            end
        end
        if ~inside
            UAV_init(i,:) = [x,y,z]; safe = true;
        end
        attempts = attempts + 1;
    end
    if ~safe
        UAV_init(i,:) = [area(1,1)+(area(1,2)-area(1,1))*rand, area(2,1)+(area(2,2)-area(2,1))*rand, mean([params.zmin params.zmax])];
    end
end

env.users = users;
env.obstacles = obstacles;
env.UAV_init = UAV_init;
end
