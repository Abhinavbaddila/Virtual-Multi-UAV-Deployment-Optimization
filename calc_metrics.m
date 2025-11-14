function [Cvec, Ivec, Uvec] = calc_metrics(UAVs, env, params)
% Calculates per-UAV coverage (Cvec), interference (Ivec), and utility U=C-I
% Coverage: sum of received signal strengths at users associated to UAV
% Association: user assigned to UAV with maximum received power from mainlobe
% Interference: sum of received interfering power from others at its associated users
N = size(UAVs,1);
M = size(env.users,1);
users = env.users;

% compute received power from each UAV to each user
Pr = zeros(N,M);
angles = zeros(N,M);
dists = zeros(N,M);
for i=1:N
    tu = UAVs(i,:); % [x,y,z]
    vec = [users(:,1)-tu(1), users(:,2)-tu(2), -tu(3)*ones(M,1)]; % vector from UAV to user
    dist = sqrt(sum(vec.^2,2));
    dists(i,:) = dist';
    % angle relative to boresight (assume antenna boresight straight down)
    % boresight vector = [0,0,-1]
    dotp = (-tu(3)*-1)./dist; % simplified because boresight straight down
    % More precise: angle = acos( (vec dot boresight) / (||vec||*||boresight||) )
    cosang = (-vec(:,3)) ./ dist; % since boresight [0 0 -1] dot vec = -vec_z
    angle_deg = acosd(min(max(cosang,-1),1));
    angles(i,:) = angle_deg';
    G = antenna_gain(angle_deg, params);
    PL = path_loss_fs(dist, params);
    Pr(i,:) = params.txPower .* G' .* PL';
end

% Assign each user to UAV with highest Pr (including possibility of none if signal too weak? Assume assigned)
[~, assoc] = max(Pr, [], 1); % assoc is index of UAV per user

% For each UAV compute coverage as sum of Pr to its associated users (or count of users could be used)
Cvec = zeros(N,1);
Ivec = zeros(N,1);
for i=1:N
    idx = find(assoc==i);
    if isempty(idx)
        Cvec(i) = 0;
        Ivec(i) = 0;
        continue;
    end
    % coverage: sum of received power from i to its users
    Cvec(i) = sum(Pr(i,idx));
    % interference: sum of received power from other UAVs at those same users
    others = setdiff(1:N, i);
    I_at_its_users = sum(sum(Pr(others, idx), 1));
    % Additionally, add interference that UAV i causes to other UAVs' users:
    otherUsersIdx = find(assoc~=i);
    I_caused = sum(Pr(i, otherUsersIdx));
    % combine both (weighting could be applied)
    Ivec(i) = I_at_its_users + 0.5*I_caused;
end

% Utility
Uvec = Cvec - Ivec;
end
