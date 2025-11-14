function plot_metrics(totalCoverage, totalInterference, totalUtility, titleStr)
figure;
iters = 1:length(totalCoverage);
plot(iters, totalCoverage, '-','LineWidth',1.4); hold on;
plot(iters, totalInterference, '--','LineWidth',1.4);
plot(iters, totalUtility, '-.','LineWidth',1.6);
xlabel('Iteration'); ylabel('Value (arbitrary units)');
legend('Total Coverage','Total Interference','Total Utility','Location','best');
grid on; title(['Performance over iterations - ' titleStr]);
end
