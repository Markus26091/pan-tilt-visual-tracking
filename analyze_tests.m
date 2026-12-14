% Pan–Tilt V1.0: recompute metrics and plot raw test logs.
% Run in MATLAB with this file saved in the analysis folder.
clear; clc;
root = fileparts(fileparts(mfilename('fullpath')));
out = fullfile(root,'matlab_results');
if ~exist(out,'dir'), mkdir(out); end
files = {'static_target_test','step_response_test','step_response_test_v2', ...
    'dynamic_tracking_test','reacquisition_test','endurance_test'};
summary = table();
for i = 1:numel(files)
    name = files{i};
    d = readtable(fullfile(root,'data',[name '.csv']));
    ok = strcmpi(string(d.target_detected),'true') | string(d.target_detected)=="1";
    t = d.time - d.time(1);
    summary = [summary; calcMetrics(d,ok,string(name),"full")]; %#ok<AGROW>
    if i==1
        w = d.time>=12 & d.time<42;
        summary = [summary; calcMetrics(d(w,:),ok(w),string(name),"logged 12–42 s")]; %#ok<AGROW>
    end
    ex = double(d.error_x); ey = double(d.error_y);
    ex(~ok) = NaN; ey(~ok) = NaN;
    f = figure('Name',name,'Color','w','Position',[100 100 1050 720]);
    tiledlayout(3,1,'TileSpacing','compact');
    a1 = nexttile; plot(t,ex,t,ey); yline(40,'--'); yline(-40,'--');
    ylabel('Error (px)'); legend('X','Y','Location','best'); grid on;
    a2 = nexttile; plot(t,d.pan_angle,t,d.tilt_angle); ylabel('Command (deg)');
    legend('PAN','TILT','Location','best'); grid on;
    a3 = nexttile; stairs(t,double(ok)); ylim([-0.1 1.1]); yticks([0 1]);
    yticklabels({'Lost','Detected'}); xlabel('Elapsed recording time (s)'); grid on;
    linkaxes([a1 a2 a3],'x'); sgtitle(strrep(name,'_',' '));
    exportgraphics(f,fullfile(out,[name '.png']),'Resolution',150);
end
writetable(summary,fullfile(out,'metrics.csv')); disp(summary);

function s = calcMetrics(d,ok,name,window)
    e = hypot(d.error_x(ok),d.error_y(ok));
    n = height(d); duration = d.time(end)-d.time(1);
    s = table(name,window,n,sum(ok),duration,100*mean(ok),mean(e), ...
        sqrt(mean(e.^2)),max(e),(n-1)/duration,1000*max(diff(d.time)), ...
        'VariableNames',{'Test','Window','Frames','Detected','Duration_s', ...
        'Detection_pct','Mean_px','RMS_px','Max_px','FPS','MaxFrameGap_ms'});
end
