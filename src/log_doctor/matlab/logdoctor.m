function R = logdoctor(binFile, opts)
%LOGDOCTOR Analyse an ArduPilot DataFlash log and load it into MATLAB.
%   R = logdoctor("flight.BIN") runs ArduPilot Log Doctor on the log and returns:
%     R.report    verdict, status, PASS/WARN/FAIL counts and flight summary
%     R.checks    table of every check: name, status, measured, limit, hint
%     R.log       every message type and field, e.g. R.log.ATT.t, R.log.ATT.Roll
%                 (time t in seconds from log start; multi-instance messages
%                 carry their instance field, e.g. R.log.IMU.I)
%     R.params    parameters, e.g. R.params.INS_HNTCH_FREQ
%     R.modes     table of flight modes (start, stop, mode)
%     R.messages  table of text messages (t, text)
%     R.spectrum  gyro noise spectrum, when the log has high-rate gyro data
%
%   R = logdoctor(file, Python="C:\Python311\python.exe") picks the Python
%   that has the package installed. By default it uses MATLAB's pyenv, then
%   "python" on the PATH.
%   R = logdoctor(file, Quiet=true) does not print the summary.
%
%   Setup, once:  pip install "ardupilot-log-doctor[matlab]"
%   See also logdoctor_timetable, logdoctor_plot.

arguments
    binFile (1,1) string
    opts.Python (1,1) string = ""
    opts.Quiet (1,1) logical = false
end

if ~isfile(binFile)
    error("logdoctor:noFile", "No such file: %s", binFile);
end
d = dir(binFile);
binFile = string(fullfile(d.folder, d.name));     % absolute path

py = opts.Python;
if py == ""
    try
        pe = pyenv;
        py = string(pe.Executable);
    catch
        py = "";
    end
end
if py == ""
    py = "python";
end

outDir = tempname;
mkdir(outDir);
cleanup = onCleanup(@() rmdir(outDir, "s"));

cmd = sprintf('"%s" -m log_doctor.cli "%s" --mat --mat-uncompressed --no-files --out "%s"', py, binFile, outDir);
[status, text] = system(cmd);
[~, stem] = fileparts(binFile);
matFile = fullfile(outDir, stem + ".mat");
if status ~= 0 || ~isfile(matFile)
    if contains(text, "No module named")
        error("logdoctor:notInstalled", ...
            "ArduPilot Log Doctor is not installed for %s.\nRun: %s -m pip install ""ardupilot-log-doctor[matlab]""", py, py);
    end
    error("logdoctor:failed", "Log Doctor could not analyse the log:\n%s", strtrim(text));
end

S = load(matFile);
R = struct();
R.report = rmfield(S.report, ["checks", "not_checked"]);
R.checks = struct2table(S.report.checks);
R.notChecked = struct2table(S.report.not_checked);
R.log = S.log;
R.params = S.params;
R.modes = struct2table(S.modes);
R.messages = struct2table(S.messages);
if isfield(S, "spectrum")
    R.spectrum = S.spectrum;
end

if ~opts.Quiet
    fprintf("%s  |  %s  |  %s\n", R.report.file, R.report.firmware, R.report.verdict);
    fprintf("PASS %d   WARN %d   FAIL %d\n", R.report.pass, R.report.warn, R.report.fail);
    bad = R.checks(R.checks.status ~= "PASS", :);
    for i = 1:height(bad)
        fprintf("  %-5s %-45s %s\n", bad.status{i}, bad.name{i}, bad.measured{i});
    end
end
end
