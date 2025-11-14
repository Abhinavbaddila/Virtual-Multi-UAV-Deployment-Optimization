function plot_3d_environment(UAVs, env, params, figTitle)
figure('Name',figTitle,'NumberTitle','off','Position',[200 100 900 700]);
hold on; grid on; box on;
% Plot ground users
scatter3(env.users(:,1), env.users(:,2), zeros(size(env.users,1),1), 8, 'k', 'filled','MarkerFaceAlpha',0.4);

% Plot obstacles as boxes
for o=1:length(env.obstacles)
    minC = env.obstacles(o).minC; maxC = env.obstacles(o).maxC;
    draw_cube(minC, maxC, 0.15);
end

% Plot UAVs
scatter3(UAVs(:,1), UAVs(:,2), UAVs(:,3), 90, 1:size(UAVs,1), 'filled');
for i=1:size(UAVs,1)
    txt = sprintf('U%d',i);
    text(UAVs(i,1)+3, UAVs(i,2)+3, UAVs(i,3)+3, txt);
    % draw downward antenna boresight line
    plot3([UAVs(i,1), UAVs(i,1)], [UAVs(i,2), UAVs(i,2)], [UAVs(i,3), 0], 'k:');
end

xlim(params.area(1,:)); ylim(params.area(2,:)); zlim([0 params.zmax+30]);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title(figTitle);
colorbar; view(45,30);
end

function draw_cube(minC, maxC, alphaVal)
% draw axis-aligned rectangular prism
[xs, ys, zs] = ndgrid([minC(1) maxC(1)], [minC(2) maxC(2)], [minC(3) maxC(3)]);
verts = [xs(:) ys(:) zs(:)];
faces = [1 3 7 5; 2 4 8 6; 1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7];
patch('Vertices',verts,'Faces',faces,'FaceColor',[0.7 0.7 0.7],'FaceAlpha',alphaVal,'EdgeColor','k');
end
