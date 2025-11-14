% CVACA_Deployment.m
% Baseline fixed-path model (CVACA-like). Drones follow fixed waypoints.
% Two drones intentionally assigned through obstacles to cause collisions.
% Smooth animation, moving obstacles. Drone and obstacle speeds equal.
clear; clc; close all;

%% Parameters
N = 6; M = 120; numObs = 5;
areaX = [0 200]; areaY = [0 200];
zmin = 15; zmax = 80;
maxIter = 120;
stepSpeed = 4;     % same speed as GameTheory
beamWidth = 60;
smoothSteps = 8;
pausePerFrame = 0.03;
rng(3);

%% Environment
users = [ (areaX(2)-areaX(1)).*rand(M,1)+areaX(1), (areaY(2)-areaY(1)).*rand(M,1)+areaY(1), zeros(M,1) ];

obs.centers = [ (areaX(2)-areaX(1)).*rand(numObs,1)+areaX(1), ...
                (areaY(2)-areaY(1)).*rand(numObs,1)+areaY(1), ...
                (0.2*(zmax)).*rand(numObs,1) ];
obs.halfSize = 6 + 10*rand(numObs,1);
obs.cubeVerts0 = cell(numObs,1);
obs.faces = cube_faces();
for o=1:numObs
    s = obs.halfSize(o);
    obs.cubeVerts0{o} = [ -s -s -s;
                           s -s -s;
                           s  s -s;
                          -s  s -s;
                          -s -s  s;
                           s -s  s;
                           s  s  s;
                          -s  s  s ];
end

% UAV initial positions
UAV = zeros(N,3);
for i=1:N
    UAV(i,:) = [ areaX(1) + (areaX(2)-areaX(1))*rand, areaY(1) + (areaY(2)-areaY(1))*rand, zmin + (zmax-zmin)*rand ];
end

%% Fixed waypoints (grid). For CVACA, drones follow assigned waypoint sequence.
% To ensure collisions for at least 1-2 drones: set the first two drones' waypoints to some obstacle centers.
waypoints = cell(N,1);
% simple grid of centers
gridX = linspace(areaX(1)+20, areaX(2)-20, ceil(sqrt(N)));
gridY = linspace(areaY(1)+20, areaY(2)-20, ceil(sqrt(N)));
idx=1;
for gx=1:length(gridX)
    for gy=1:length(gridY)
        if idx<=N
            waypoints{idx} = [gridX(gx), gridY(gy), zmin + (zmax-zmin)/2];
            idx = idx+1;
        end
    end
end
% Force first two drones to have waypoints through obstacles (to cause collisions)
for k=1:min(2,numObs)
    waypoints{k} = [ obs.centers(k,1), obs.centers(k,2), max(5, obs.centers(k,3)) ]; % go through obstacle center
end

%% Visuals
figure('Name','CVACA Baseline (Fixed Paths)','Color','w','Units','normalized','Position',[0.05 0.05 0.6 0.75]);
ax = axes('XLim',areaX,'YLim',areaY,'ZLim',[0 zmax+20]); view(45,28); grid on; hold on;
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('CVACA Baseline: Fixed Paths (some drones will collide)');

hUsers = scatter3(users(:,1), users(:,2), users(:,3), 12, [0.1 0.6 1], 'filled','MarkerFaceAlpha',0.6);

hObs = gobjects(numObs,1);
for o=1:numObs
    verts = obs.cubeVerts0{o} + obs.centers(o,:);
    hObs(o) = patch('Vertices', verts, 'Faces', obs.faces, 'FaceColor',[0.6 0.6 0.6], 'FaceAlpha',0.95, 'EdgeColor',[0.2 0.2 0.2]);
end

hUAVlines = gobjects(N,3);
hUAVcone = gobjects(N,1);
for i=1:N
    [lx,ly,lz] = drone_line_coords(UAV(i,:));
    hUAVlines(i,1) = plot3(lx(1,:),ly(1,:),lz(1,:),'b-','LineWidth',2);
    hUAVlines(i,2) = plot3(lx(2,:),ly(2,:),lz(2,:),'b-','LineWidth',2);
    hUAVlines(i,3) = plot3(lx(3,:),ly(3,:),lz(3,:),'b-','LineWidth',1.2);
    [Xc,Yc,Zc] = cone_mesh(UAV(i,:), beamWidth);
    hUAVcone(i) = surf(Xc, Yc, Zc, 'FaceAlpha',0.12, 'EdgeColor','none', 'FaceColor',[0.4 0.8 1]);
end
drawnow;

%% Simulation: each UAV moves along its waypoint (fixed path). No collision avoidance.
totalCov = zeros(maxIter,1); totalInt=zeros(maxIter,1); totalUtil=zeros(maxIter,1);
% keep waypoint index (they go to waypoint and then loop nearby pattern)
wpIdx = ones(N,1);

for it=1:maxIter
    oldObs = obs.centers;
    oldUAV = UAV;
    % move obstacles (same speed)
    obs.centers = obs.centers + (randn(size(obs.centers))*0.6)*stepSpeed;
    obs.centers(:,1) = min(max(obs.centers(:,1), areaX(1)), areaX(2));
    obs.centers(:,2) = min(max(obs.centers(:,2), areaY(1)), areaY(2));
    obs.centers(:,3) = min(max(obs.centers(:,3), 0), zmax-5);
    
    % Update UAV positions: move toward current waypoint with fixed step (no avoidance)
    for i=1:N
        target = waypoints{i};
        dir = target - UAV(i,:);
        dist = norm(dir);
        if dist > 1
            stepVec = (dir / dist) * stepSpeed;
            UAV(i,:) = UAV(i,:) + stepVec;
        else
            % reached waypoint: small local pattern (lawnmower) or switch to next
            % small circle around waypoint
            ang = 0.2*it + i;
            UAV(i,1:2) = UAV(i,1:2) + 0.5*[cos(ang), sin(ang)];
        end
        % clamp altitude
        UAV(i,3) = min(max(UAV(i,3), zmin), zmax);
    end
    
    % compute metrics
    [Cvec,Ivec,Uvec] = calc_all_metrics(UAV, users, beamWidth);
    totalCov(it) = sum(Cvec); totalInt(it) = sum(Ivec); totalUtil(it) = sum(Uvec);
    
    % smoothing interpolation
    for s=1:smoothSteps
        t = s/smoothSteps;
        interpObs = oldObs + (obs.centers - oldObs).*t;
        interpUAV = oldUAV + (UAV - oldUAV).*t;
        % update obstacles
        for o=1:numObs
            verts = obs.cubeVerts0{o} + interpObs(o,:);
            set(hObs(o),'Vertices', verts);
        end
        % update UAV visuals and detect collisions to color red
        for i=1:N
            coll = false;
            % collision with obstacles (use real obs.centers to reflect moving obstacles)
            for o=1:numObs
                if point_in_cube(interpUAV(i,:), obs.centers(o,:), obs.halfSize(o))
                    coll = true; break;
                end
            end
            % UAV-UAV collision (close proximity)
            for j=1:N
                if j~=i && norm(interpUAV(i,:) - interpUAV(j,:)) < 6
                    coll = true; break;
                end
            end
            color = [0 0.45 0.74];
            if coll, color = [1 0 0]; end
            [lx,ly,lz] = drone_line_coords(interpUAV(i,:));
            set(hUAVlines(i,1),'XData',lx(1,:),'YData',ly(1,:),'ZData',lz(1,:),'Color',color);
            set(hUAVlines(i,2),'XData',lx(2,:),'YData',ly(2,:),'ZData',lz(2,:),'Color',color);
            set(hUAVlines(i,3),'XData',lx(3,:),'YData',ly(3,:),'ZData',lz(3,:),'Color',color);
            [Xc,Yc,Zc] = cone_mesh(interpUAV(i,:), beamWidth);
            set(hUAVcone(i),'XData',Xc,'YData',Yc,'ZData',Zc,'FaceColor',[0.4 0.8 1].*0.9 + 0.1*(1-color));
        end
        drawnow; pause(pausePerFrame);
    end
    
    if mod(it,10)==0 || it==1
        fprintf('CVACA Iter %d: TotalCov=%.2f TotalInt=%.2f TotalUtil=%.2f\n', it, totalCov(it), totalInt(it), totalUtil(it));
    end
end

%% Plot metrics
figure('Name','CVACA Metrics','Color','w');
plot(totalCov,'LineWidth',1.6); hold on; plot(totalInt,'LineWidth',1.6); plot(totalUtil,'LineWidth',1.6);
legend('TotalCoverage','TotalInterference','TotalUtility'); xlabel('Iteration'); grid on; title('CVACA: Metrics');

%% ---------------- Helper functions ----------------
function faces = cube_faces()
    faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end

function tf = point_in_cube(pt, center, halfSize)
    tf = all( abs(pt - center) <= halfSize + 1e-6 );
end

function [lx,ly,lz] = drone_line_coords(center)
    arm = 5;
    lx = [ center(1)-arm, center(1)+arm;
           center(1), center(1);
           center(1), center(1) ];
    ly = [ center(2), center(2);
           center(2)-arm, center(2)+arm;
           center(2), center(2) ];
    lz = [ center(3), center(3);
           center(3), center(3);
           center(3)-1, center(3)+1 ];
end

function [X,Y,Z] = cone_mesh(pos, beamW)
    h = pos(3);
    if h<=0, h=0.1; end
    r = h / tand(beamW/2);
    [Xc,Yc,Zc] = cylinder([0 r], 28);
    Zc = -Zc * h + h;
    X = Xc + pos(1); Y = Yc + pos(2); Z = Zc;
end

function [Cvec,Ivec,Uvec] = calc_all_metrics(UAVmat, usersMat, beamW)
    Nn = size(UAVmat,1); Mm = size(usersMat,1);
    Pr = zeros(Nn, Mm);
    for uu=1:Nn
        vec = usersMat(:,1:2) - UAVmat(uu,1:2);
        dist = sqrt(sum(vec.^2,2) + (UAVmat(uu,3)).^2);
        angle = acosd( (-UAVmat(uu,3)) ./ dist );
        G = antenna_gain(angle, beamW);
        PL = 1./(max(dist,1).^2);
        Pr(uu,:) = (G .* PL)'; 
    end
    [~, assoc] = max(Pr,[],1);
    Cvec = zeros(Nn,1); Ivec = zeros(Nn,1);
    for i=1:Nn
        idx = find(assoc==i);
        if ~isempty(idx)
            Cvec(i) = sum(Pr(i,idx));
            others = setdiff(1:Nn,i);
            Ivec(i) = sum(sum(Pr(others, idx)));
        end
    end
    Uvec = Cvec - Ivec;
end

function G = antenna_gain(angle_deg, beamW)
    n = max(1, round(12*(60/beamW)));
    angle_deg = min(max(angle_deg,0), 180);
    G = (cosd(angle_deg)).^n;
    G(angle_deg > 90) = 0.01;
    G = G + 0.01;
end
