%% ArduPilot Log Doctor in MATLAB
% Setup, once (in a terminal):  pip install "ardupilot-log-doctor[matlab]"
% Then add the functions to the MATLAB path (log-doctor prints where pip put them):
[~, p] = system("python -m log_doctor.cli --matlab-path"); addpath(strtrim(p));

R = logdoctor("flight.BIN");          % analyse + load every message

%% The health report as a table
R.checks(R.checks.status ~= "PASS", ["name", "status", "measured", "limit"])

%% Any message, any field
att = logdoctor_timetable(R.log.ATT);
imu1 = logdoctor_timetable(R.log.IMU, 1);   % second IMU
plot(att.Time, att.Roll - att.DesRoll); ylabel("Roll error (deg)");

%% Quick-look figure
logdoctor_plot(R);

%% Parameters
R.params.INS_HNTCH_FREQ
