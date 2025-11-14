function newPos = cvaca_move(currentPos, waypointXY, env, params, iter)
% Simple movement: move toward assigned waypoint in XY while following a slow oscillation (lawnmower)
speed = 6; % meters per iteration
dir = [waypointXY(1)-currentPos(1), waypointXY(2)-currentPos(2)];
d = norm(dir);
if d>1
    stepXY = (dir / d) * min(speed, d);
else
    % small circle/lawnmower local motion
    stepXY = [5*cos(0.1*iter + currentPos(1)), 5*sin(0.1*iter + currentPos(2))];
end
% altitude oscillation to emulate scanning
zAmp = 8;
newZ = currentPos(3) + 0.2*zAmp*sin(0.05*iter + currentPos(1));
newZ = min(max(newZ, params.zmin), params.zmax);
newPos = [currentPos(1)+stepXY(1), currentPos(2)+stepXY(2), newZ];

% avoid obstacles by simple repulsive correction if inside footprint
for o=1:length(env.obstacles)
    minC = env.obstacles(o).minC; maxC = env.obstacles(o).maxC;
    if newPos(1)>=minC(1) && newPos(1)<=maxC(1) && newPos(2)>=minC(2) && newPos(2)<=maxC(2) && newPos(3)<=maxC(3)
        % push to nearest safe side
        newPos(1) = newPos(1) + sign(newPos(1)-((minC(1)+maxC(1))/2)) * 30;
        newPos(2) = newPos(2) + sign(newPos(2)-((minC(2)+maxC(2))/2)) * 30;
        newPos(3) = max(newPos(3), maxC(3)+10);
    end
end

% clamp to area
newPos(1) = min(max(newPos(1), params.area(1,1)), params.area(1,2));
newPos(2) = min(max(newPos(2), params.area(2,1)), params.area(2,2));
end
