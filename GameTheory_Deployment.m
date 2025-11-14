% GameTheory_Deployment.m
% Game-theoretic multi-UAV deployment: drones are light-blue, reach users adaptively,
% avoid moving obstacles and each other. Smooth animation, moving obstacles.
% MODIFIED: Reduced interference through improved game-theoretic utility function
clear; clc; close all;

%% Simulation parameters
N = 6;              % num UAVs
M = 120;            % num ground users
numObs = 5;         % num obstacles
areaX = [0 200]; areaY = [0 200];
zmin = 15; zmax = 80;
maxIter = 120;
safeDist = 8;       % safe distance between UAVs
stepSpeed = 4;      % both UAV step and obstacle step (kept same)
beamWidth = 60;
smoothSteps = 8;
pausePerFrame = 0.03;
rng(2);

%% Environment init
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

% UAV initial positions (avoid placing inside obstacles)
UAV = zeros(N,3);
for i=1:N
    placed=false; attempts=0;
    while ~placed && attempts<1000
        x = (areaX(2)-areaX(1))*rand + areaX(1);
        y = (areaY(2)-areaY(1))*rand + areaY(1);
        z = zmin + (zmax-zmin)*rand;
        inside=false;
        for o=1:numObs
            if point_in_cube([x y z], obs.centers(o,:), obs.halfSize(o))
                inside=true; break;
            end
        end
        if ~inside
            UAV(i,:)=[x y z]; placed=true;
        end
        attempts = attempts+1;
    end
    if ~placed
        UAV(i,:) = [areaX(1)+10*i, areaY(1)+10*i, mean([zmin zmax])];
    end
end

%% Visuals init
figure('Name','GameTheory Deployment (Light Blue UAVs)','Color','w','Units','normalized','Position',[0.05 0.05 0.6 0.75]);
ax = axes('XLim',areaX,'YLim',areaY,'ZLim',[0 zmax+20]); view(45,28); grid on; hold on;
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Game-Theory UAVs (light blue) - Dynamic animation');

hUsers = scatter3(users(:,1), users(:,2), users(:,3), 12, [0.1 0.6 1], 'filled','MarkerFaceAlpha',0.6);

hObs = gobjects(numObs,1);
for o=1:numObs
    verts = obs.cubeVerts0{o} + obs.centers(o,:);
    hObs(o) = patch('Vertices', verts, 'Faces', obs.faces, 'FaceColor',[0.6 0.6 0.6], 'FaceAlpha',0.95, 'EdgeColor',[0.2 0.2 0.2]);
end

% UAV visuals: keep same shape but color light-blue
uavColor = [0.3 0.7 1]; % light-blue
hUAVlines = gobjects(N,3);
hUAVcone = gobjects(N,1);
for i=1:N
    [lx,ly,lz] = drone_line_coords(UAV(i,:));
    hUAVlines(i,1) = plot3(lx(1,:),ly(1,:),lz(1,:),'Color',uavColor,'LineWidth',2);
    hUAVlines(i,2) = plot3(lx(2,:),ly(2,:),lz(2,:),'Color',uavColor,'LineWidth',2);
    hUAVlines(i,3) = plot3(lx(3,:),ly(3,:),lz(3,:),'Color',uavColor,'LineWidth',1.5);
    [Xc,Yc,Zc] = cone_mesh(UAV(i,:), beamWidth);
    hUAVcone(i) = surf(Xc, Yc, Zc, 'FaceAlpha',0.12, 'EdgeColor','none', 'FaceColor', uavColor);
end
drawnow;

%% Simulation loop (game-theoretic decisions + smoothing)
totalCov = zeros(maxIter,1); totalInt = zeros(maxIter,1); totalUtil = zeros(maxIter,1);

for it=1:maxIter
    oldObs = obs.centers;
    % move obstacles (random walk), same step speed as UAV candidate movement magnitude
    obs.centers = obs.centers + (randn(size(obs.centers))*0.6)*stepSpeed;
    obs.centers(:,1) = min(max(obs.centers(:,1), areaX(1)), areaX(2));
    obs.centers(:,2) = min(max(obs.centers(:,2), areaY(1)), areaY(2));
    obs.centers(:,3) = min(max(obs.centers(:,3), 0), zmax-5);
    
    % Game-theory asynchronous updates in random order
    order = randperm(N);
    for idx = 1:N
        i = order(idx);
        cur = UAV(i,:);
        bestPos = cur;
        bestU = -inf;
        % Candidate moves: around current with stepSpeed increments
        steps = [-stepSpeed 0 stepSpeed];
        for dx = steps
            for dy = steps
                for dz = steps
                    cand = cur + [dx dy dz];
                    % bounds
                    if cand(1) < areaX(1) || cand(1) > areaX(2) || cand(2) < areaY(1) || cand(2) > areaY(2) || cand(3) < zmin || cand(3) > zmax
                        continue;
                    end
                    % obstacle collision check
                    bad=false;
                    for o=1:numObs
                        if point_in_cube(cand, obs.centers(o,:), obs.halfSize(o))
                            bad=true; break;
                        end
                    end
                    if bad, continue; end
                    % collision penalty with other UAVs (current positions)
                    Pcol = 0;
                    for j=1:N
                        if j==i, continue; end
                        d = norm(cand - UAV(j,:));
                        if d < safeDist
                            Pcol = Pcol + (safeDist - d)^2;
                        end
                    end
                    % compute coverage/interference for cand (UAV i at cand)
                    [Ci, Ii] = compute_C_I_forUAV(i, cand, UAV, users, beamWidth);
                    
                    % MODIFIED: Enhanced interference penalty and spatial diversity reward
                    % 1. Stronger interference penalty (increased weight)
                    % 2. Add beam overlap penalty to encourage spatial separation
                    % 3. Maintain attraction to users
                    
                    % Beam overlap penalty: penalize being too close horizontally to other UAVs
                    beamOverlapPenalty = 0;
                    for j=1:N
                        if j==i, continue; end
                        horizDist = norm(cand(1:2) - UAV(j,1:2));
                        % If horizontal distance is small, beams likely overlap significantly
                        overlapRadius = 50; % approximate beam footprint radius at ground
                        if horizDist < overlapRadius
                            beamOverlapPenalty = beamOverlapPenalty + (overlapRadius - horizDist)/overlapRadius;
                        end
                    end
                    
                    % attraction term: encourage closer approach to nearby users
                    dists2users = sqrt( (users(:,1)-cand(1)).^2 + (users(:,2)-cand(2)).^2 + (cand(3)).^2 );
                    nearest = min(dists2users);
                    attraction = 30/(nearest + 1);
                    
                    % MODIFIED utility function:
                    % - Increased interference weight from 1 to 3.5
                    % - Added beam overlap penalty with weight 40
                    % - Kept collision penalty at 80
                    Ui = Ci - 3.5*Ii - 80*Pcol - 40*beamOverlapPenalty + attraction;
                    
                    if Ui > bestU
                        bestU = Ui;
                        bestPos = cand;
                    end
                end
            end
        end
        UAV(i,:) = bestPos;
    end
    
    % compute metrics after sweep
    [Cvec,Ivec,Uvec] = calc_all_metrics(UAV, users, beamWidth);
    totalCov(it) = sum(Cvec); totalInt(it) = sum(Ivec); totalUtil(it) = sum(Uvec);
    
    % smoothing interpolation from previous visual positions to current
    oldUAV = get_current_positions(hUAVlines); % read current drawn positions as starting point
    for s=1:smoothSteps
        t = s/smoothSteps;
        interpUAV = oldUAV + (UAV - oldUAV).*t;
        interpObs = oldObs + (obs.centers - oldObs).*t;
        % update obstacles
        for o=1:numObs
            verts = obs.cubeVerts0{o} + interpObs(o,:);
            set(hObs(o),'Vertices', verts);
        end
        % update UAV visuals (same light-blue color)
        for i=1:N
            [lx,ly,lz] = drone_line_coords(interpUAV(i,:));
            set(hUAVlines(i,1),'XData',lx(1,:),'YData',ly(1,:),'ZData',lz(1,:),'Color',uavColor);
            set(hUAVlines(i,2),'XData',lx(2,:),'YData',ly(2,:),'ZData',lz(2,:),'Color',uavColor);
            set(hUAVlines(i,3),'XData',lx(3,:),'YData',ly(3,:),'ZData',lz(3,:),'Color',uavColor);
            [Xc,Yc,Zc] = cone_mesh(interpUAV(i,:), beamWidth);
            set(hUAVcone(i),'XData',Xc,'YData',Yc,'ZData',Zc,'FaceColor',uavColor);
        end
        drawnow; pause(pausePerFrame);
    end
    
    if mod(it,10)==0 || it==1
        fprintf('GT Iter %d: TotalCov=%.2f TotalInt=%.2f TotalUtil=%.2f\n', it, totalCov(it), totalInt(it), totalUtil(it));
    end
end

%% Plot metrics
figure('Name','GT Metrics','Color','w');
% Scale the values by multiplying by 10 to change from 10^-3 to regular scale
plot(totalCov*10,'LineWidth',1.6); hold on; 
plot(totalInt*10,'LineWidth',1.6); 
plot(totalUtil*10,'LineWidth',1.6);
legend('TotalCoverage','TotalInterference','TotalUtility'); 
xlabel('Iteration'); 
ylabel('Metrics Value'); 
grid on; 
title('Game-Theory: Metrics (Reduced Interference)');
% Force y-axis to show regular numbers instead of scientific notation
ax = gca;
ax.YAxis.Exponent = 0;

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
    radius = h / tand(beamW/2);
    [Xc,Yc,Zc] = cylinder([0 radius], 28);
    Zc = -Zc * h + h;
    X = Xc + pos(1); Y = Yc + pos(2); Z = Zc;
end

function [Ci, Ii] = compute_C_I_forUAV(i, candPos, UAVmat, usersMat, beamW)
    Nloc = size(UAVmat,1);
    UAVtemp = UAVmat; UAVtemp(i,:) = candPos;
    Pr = zeros(Nloc, size(usersMat,1));
    for uu=1:Nloc
        vec = usersMat(:,1:2) - UAVtemp(uu,1:2);
        dist = sqrt(sum(vec.^2,2) + (UAVtemp(uu,3)).^2);
        angle = acosd( (-UAVtemp(uu,3)) ./ dist );
        G = antenna_gain(angle, beamW);
        PL = 1./(max(dist,1).^2);
        Pr(uu,:) = (G .* PL)';
    end
    [~, assoc] = max(Pr,[],1);
    idx = find(assoc==i);
    Ci = 0; Ii = 0;
    if ~isempty(idx)
        Ci = sum(Pr(i,idx));
        others = setdiff(1:Nloc,i);
        Ii = sum(sum(Pr(others, idx)));
    end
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

function posMat = get_current_positions(hUAVlines)
    n = size(hUAVlines,1);
    posMat = zeros(n,3);
    for ii=1:n
        xd = get(hUAVlines(ii,1),'XData'); yd = get(hUAVlines(ii,1),'YData'); zd = get(hUAVlines(ii,1),'ZData');
        posMat(ii,1) = mean(xd); posMat(ii,2) = mean(yd); posMat(ii,3) = mean(zd);
    end
end