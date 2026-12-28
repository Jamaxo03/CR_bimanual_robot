function PlotCooperation(sig, tGrasp, tStop)
    %PLOTCOOPERATION Plots for point 3.2 of the assignment.
    %
    % All velocities are [6xN], [angular; linear], at the object origin:
    %   sig.xDes            desired object velocity
    %   sig.xL, sig.xR      non-cooperative velocities (TPIK1)
    %   sig.xCoop           cooperative velocity (coordination policy)
    %   sig.actL, sig.actR  actual velocities (TPIK2)
    
    plotComponents(sig.t, 'Non-cooperative and cooperative velocities', ...
        {sig.xDes, sig.xL, sig.xR, sig.xCoop}, ...
        ["desired", "non-coop. left", "non-coop. right", "cooperative"], ...
        {'k-', 'b-', 'r-', 'g--'}, tGrasp, tStop);
    
    plotComponents(sig.t, 'Cooperative and actual velocities', ...
        {sig.xCoop, sig.actL, sig.actR}, ...
        ["cooperative", "actual left", "actual right"], ...
        {'g-', 'b--', 'r:'}, tGrasp, tStop);
    
    % Which arm is in difficulty, and which one adapts
    figure('Name', 'Cooperation summary', 'Position', [150 100 900 600]);
    layout = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    refs   = {sig.xDes, sig.xCoop};
    titles = ["Distance from the desired velocity (arm in difficulty)", "Distance from the cooperative velocity (arm that adapts)"];
    for r = 1:2
        nexttile;
        plot(sig.t, vecnorm(refs{r} - sig.xL), 'b', sig.t, vecnorm(refs{r} - sig.xR), 'r', 'LineWidth', 1.3);
        grid on; xlim([0 sig.t(end)]); title(titles(r));
        legend(["left", "right"], 'Location', 'eastoutside', 'AutoUpdate', 'off');
        drawEvents(tGrasp, tStop);
    end
    xlabel(layout, 't [s]');
end

function plotComponents(t, name, signals, labels, styles, tGrasp, tStop)
    rows  = [4 1; 5 2; 6 3];                  % linear on the left, angular on the right
    names = ["v_x [m/s]", "\omega_x [rad/s]"; "v_y [m/s]", "\omega_y [rad/s]"; "v_z [m/s]", "\omega_z [rad/s]"];
    figure('Name', name, 'Position', [100 50 1100 800]);
    layout = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    for r = 1:3
        for c = 1:2
            nexttile; hold on;
            for k = 1:numel(signals)
                h = plot(t, signals{k}(rows(r,c),:), styles{k}, 'LineWidth', 1.4);
                if k == 1, h.LineWidth = 4; h.Color(4) = 0.35; end   % thick and transparent: visible under the others
            end
            grid on; xlim([0 t(end)]); title(names(r,c));
            if r == 1 && c == 1
                lg = legend(labels, 'Orientation', 'horizontal', 'AutoUpdate', 'off');
                lg.Layout.Tile = 'north';
            end
            drawEvents(tGrasp, tStop);
        end
    end
    xlabel(layout, 't [s]');
end

function drawEvents(tGrasp, tStop)
    if ~isnan(tGrasp), xline(tGrasp, '--k', 'grasp'); end
    if ~isnan(tStop),  xline(tStop,  '--r', 'stop');  end
end
