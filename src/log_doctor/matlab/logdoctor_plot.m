function fig = logdoctor_plot(R)
%LOGDOCTOR_PLOT Quick look at a log loaded with logdoctor: altitude,
%   vibration, attitude and battery, with flight modes shaded.
%   fig = logdoctor_plot(logdoctor("flight.BIN"))

L = R.log;
fig = figure("Name", R.report.file, "Color", "w");
tl = tiledlayout(fig, 4, 1, "TileSpacing", "compact");
title(tl, sprintf("%s  |  %s", R.report.file, R.report.verdict), "Interpreter", "none");

ax = gobjects(4, 1);
ax(1) = nexttile(tl);
if isfield(L, "POS") && isfield(L.POS, "RelHomeAlt")
    plot(L.POS.t, L.POS.RelHomeAlt);
elseif isfield(L, "BARO")
    plot(L.BARO.t(L.BARO.I == 0), L.BARO.Alt(L.BARO.I == 0));
end
ylabel("Altitude (m)");

ax(2) = nexttile(tl);
if isfield(L, "VIBE")
    sel = L.VIBE.IMU == 0;
    plot(L.VIBE.t(sel), [L.VIBE.VibeX(sel), L.VIBE.VibeY(sel), L.VIBE.VibeZ(sel)]);
    yline(30, "r:");
    legend("X", "Y", "Z", "Location", "northwest");
end
ylabel("Vibration (m/s^2)");

ax(3) = nexttile(tl);
if isfield(L, "ATT")
    plot(L.ATT.t, [L.ATT.DesRoll, L.ATT.Roll, L.ATT.Pitch]);
    legend("roll demanded", "roll", "pitch", "Location", "northwest");
end
ylabel("Attitude (deg)");

ax(4) = nexttile(tl);
if isfield(L, "BAT")
    sel = L.BAT.Inst == 0;
    yyaxis left; plot(L.BAT.t(sel), L.BAT.Volt(sel)); ylabel("Volts");
    yyaxis right; plot(L.BAT.t(sel), L.BAT.Curr(sel)); ylabel("Amps");
end
xlabel("Time since log start (s)");

colours = lines(8) * 0.25 + 0.75;
names = unique(R.modes.mode, "stable");
for a = ax(1:3)'
    yl = ylim(a);
    hold(a, "on");
    for i = 1:height(R.modes)
        c = colours(mod(find(strcmp(names, R.modes.mode{i})) - 1, 8) + 1, :);
        p = patch(a, [R.modes.start(i) R.modes.stop(i) R.modes.stop(i) R.modes.start(i)], ...
            [yl(1) yl(1) yl(2) yl(2)], c, "EdgeColor", "none", "HandleVisibility", "off");
        uistack(p, "bottom");
    end
    hold(a, "off");
    grid(a, "on");
end
linkaxes(ax, "x");
end
