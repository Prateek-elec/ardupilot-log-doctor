function TT = logdoctor_timetable(msg, instance)
%LOGDOCTOR_TIMETABLE One log message as a MATLAB timetable.
%   TT = logdoctor_timetable(R.log.ATT) gives a timetable with Time in
%   seconds from log start and one variable per numeric field.
%   TT = logdoctor_timetable(R.log.IMU, 1) keeps only instance 1 (second IMU),
%   using the message's instance field (I, IMU, C, Inst or Instance).

arguments
    msg (1,1) struct
    instance double = []
end
if ~isfield(msg, "t")
    error("logdoctor:noTime", "This message has no TimeUS field, so it can't be a timetable.");
end
keep = true(numel(msg.t), 1);
if ~isempty(instance)
    f = intersect(["I", "IMU", "C", "Inst", "Instance"], string(fieldnames(msg)), "stable");
    if isempty(f)
        error("logdoctor:noInstance", "This message has no instance field.");
    end
    keep = msg.(f(1)) == instance;
end
names = setdiff(string(fieldnames(msg)), ["t", "TimeUS"], "stable");
vars = {};
used = strings(0);
for n = names'
    v = msg.(n);
    if isnumeric(v) && size(v, 1) == numel(keep)
        vars{end+1} = v(keep, :); %#ok<AGROW>
        used(end+1) = n; %#ok<AGROW>
    end
end
TT = timetable(seconds(msg.t(keep)), vars{:}, 'VariableNames', cellstr(used));
end
