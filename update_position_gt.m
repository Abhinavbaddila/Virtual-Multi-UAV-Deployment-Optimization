function [bestPos, bestUtility, bestMetrics] = update_position_gt(i, UAVs, env, params)
% For UAV i perform a local candidate search (asynchronous best-response).
% Candidate positions sample nearby xy and z, respecting obstacles. Choose position maximizing utility.
% UAVs: current Nx3 matrix (before update). This function returns updated pos for UAV i (or same if none better)

N = size(UAVs,1);
curPos = UAVs(i,:);
% Candidate search parameters
radiusXY = 60; % meters to search around current XY
radiusZ = 30;
numCandidates = 24; % sample number of candidates
angles = linspace(0,360,numCandidates+1); angles(end)=[];
radii = radiusXY * (0.2 + 0.8*rand(1,numCandidates));
zCandidates = curPos(3) + (-1 + 2*rand(1,numCandidates))*radiusZ;
% Form candidate list
candPos = zeros(numCandidates,3);
for k=1:numCandidates
    candPos(k,1) = curPos(1) + radii(k)*cosd(angles(k));
    candPos(k,2) = curPos(2) + radii(k)*sind(angles(k));
    candPos(k,3) = min(max(params.zmin, zCandidates(k)), params.zmax);
end
% include staying put
candPos = [candPos; curPos];

bestUtility = -inf;
bestPos = curPos;
bestMetrics = [];

% Test each candidate
for c=1:size(candPos,1)
    p = candPos(c,:);
    % Check inside area bounds
    if p(1)<params.area(1,1) || p(1)>params.area(1,2) || p(2)<params.area(2,1) || p(2)>params.area(2,2)
        continue;
    end
    % Check obstacle collision: if point inside any obstacle volume, reject
    insideObs = false;
    for o=1:length(env.obstacles)
        if p(1)>=env.obstacles(o).minC(1) && p(1)<=env.obstacles(o).maxC(1) && ...
           p(2)>=env.obstacles(o).minC(2) && p(2)<=env.obstacles(o).maxC(2) && ...
           p(3)<=env.obstacles(o).maxC(3)
            insideObs = true; break;
        end
    end
    if insideObs
        continue;
    end
    
    % Evaluate utility when UAV i is at p while others stay same
    UAVs_test = UAVs;
    UAVs_test(i,:) = p;
    [Cvec, Ivec, Uvec] = calc_metrics(UAVs_test, env, params);
    u = Uvec(i);
    % soft penalty for being too close to other UAVs (avoid collisions)
    dmin = min(sqrt(sum((UAVs_test(setdiff(1:N,i),:)-p).^2,2)));
    if isempty(dmin), dmin = inf; end
    if dmin < 5
        u = u - 100; % strong penalty
    elseif dmin < 20
        u = u - 1*(20-dmin);
    end
    
    % Keep best
    if u > bestUtility + params.convergenceTol
        bestUtility = u;
        bestPos = p;
        bestMetrics.Cvec = Cvec; bestMetrics.Ivec = Ivec; bestMetrics.Uvec = Uvec;
    end
end

% If best pos is same as current, return unchanged
end
