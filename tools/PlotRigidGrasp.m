function PlotRigidGrasp(sig, tGrasp, tStop)
    %PLOTRIGIDGRASP Plots for points 2.3 and 2.4 of the assignment.
    %
    % sig.t    [1xN]   time [s]
    % sig.vDes [6xN]   desired object velocity [angular; linear]
    % sig.vL   [6xN]   object velocity imposed by the left arm
    % sig.vR   [6xN]   object velocity imposed by the right arm
    % sig.wTeL, sig.wTeR [4x4xN] end-effector poses
    
    %% 2.3 Object velocity and differences
    if isfield(sig, 'vL')
        diffL  = sig.vDes - sig.vL;
        diffR  = sig.vDes - sig.vR;
        diffLR = sig.vL - sig.vR;
        data  = {sig.vDes, diffL, diffR, diffLR};
        names = ["Desired object velocity", "Desired - left arm", "Desired - right arm", "Left arm - right arm"];
        rows  = {4:6, 1:3};                       % linear, angular
        units = ["[m/s]", "[rad/s]"];
        labels = {["v_x","v_y","v_z"], ["\omega_x","\omega_y","\omega_z"]};
        
        figure('Name', 'Object velocity', 'Position', [100 50 1100 850]);
        layout = tiledlayout(4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        for r = 1:4
            for c = 1:2
                nexttile;
                plot(sig.t, data{r}(rows{c},:)', 'LineWidth', 1.3);
                grid on; xlim([0 sig.t(end)]);
                ylabel(units(c));
                if r == 1
                    hold on;
                    set(gca, 'ColorOrderIndex', 1);      % same colors as the desired velocity
                    plot(sig.t, sig.vL(rows{c},:)', '--', 'LineWidth', 1.3);
                    title('Object velocity: desired (solid), actual (dashed)');
                    legend(labels{c}, 'Location', 'eastoutside', 'AutoUpdate', 'off');
                else
                    % Same scale in the three difference plots, so they can be compared
                    m = max(abs([diffL(rows{c},:) diffR(rows{c},:)]), [], 'all');
                    ylim(1.1*max(m, 0.01)*[-1 1]);
                    title(sprintf('%s (max %.1e)', names(r), max(abs(data{r}(rows{c},:)), [], 'all')));
                end
                drawEvents(tGrasp, tStop);
            end
        end
        xlabel(layout, 't [s]');
    end
    
    %% 2.4 Distance and rotation vector between the end-effectors
    N = numel(sig.t);
    d   = zeros(1,N);
    rho = zeros(3,N);                         % projected on the left end-effector frame
    quatPrev = [];
    for k = 1:N
        eLTeR = sig.wTeL(:,:,k) \ sig.wTeR(:,:,k);
        d(k) = norm(eLTeR(1:3,4));
    
        % The relative rotation is close to pi, where the rotation vector can
        % change sign: keep the quaternion continuous with the previous one.
        quat = rotm2quat(eLTeR(1:3,1:3));
        if ~isempty(quatPrev) && dot(quat, quatPrev) < 0
            quat = -quat;
        end
        quatPrev = quat;
        n = norm(quat(2:4));
        if n > 1e-9
            rho(:,k) = 2*atan2(n, quat(1)) * quat(2:4)'/n;
        end
    end
    
    figure('Name', 'Rigid grasp check', 'Position', [150 100 900 600]);
    layout = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    held = sig.t > tGrasp;                    % all false if tGrasp is NaN
    
    nexttile;
    plot(sig.t, d, 'LineWidth', 1.3); grid on; xlim([0 sig.t(end)]);
    ylabel('[m]');
    title(titleWithVariation('Distance between the end-effectors', d(held)*1e3, 'mm'));
    drawEvents(tGrasp, tStop);
    
    nexttile;
    plot(sig.t, rho', 'LineWidth', 1.3); grid on; xlim([0 sig.t(end)]);
    ylabel('[rad]');
    legend(["\rho_x","\rho_y","\rho_z"], 'Location', 'eastoutside', 'AutoUpdate', 'off');
    title(titleWithVariation('Rotation vector between the end-effectors', rho(:,held), 'rad'));
    drawEvents(tGrasp, tStop);
    xlabel(layout, 't [s]');
end

function drawEvents(tGrasp, tStop)
    if ~isnan(tGrasp), xline(tGrasp, '--k', 'grasp'); end
    if ~isnan(tStop),  xline(tStop,  '--r', 'stop');  end
end

function s = titleWithVariation(name, x, unit)
    s = name;
    if ~isempty(x)
        s = sprintf('%s (max variation after grasp: %.2g %s)', name, max(max(x,[],2) - min(x,[],2)), unit);
    end
end