function w = wwLoadTMY(csvFile)
%WWLOADTMY Read a PVGIS typical-meteorological-year CSV (hourly, UTC).
%   w = wwLoadTMY(file) returns a struct of 8760x1 columns sorted by hour of
%   year: doy, hourUTC, T2m [C], GHI, DNI, DHI [W/m^2], WS10 [m/s], WD10 [deg].
%   PVGIS builds a TMY from months of different years; the year is dropped and
%   every month is placed in a common non-leap year (2026) for sun geometry.

txt = fileread(csvFile);
lines = regexp(txt, '\r?\n', 'split');
head = find(strncmp(lines, 'time(UTC)', 9), 1);
if isempty(head)
    error('wwLoadTMY:format', 'No "time(UTC)" header found in %s', csvFile);
end
isData = ~cellfun(@isempty, regexp(lines(head+1:end), '^\d{8}:\d{4},', 'once'));
last = head + find(~isData, 1) - 1;
if isempty(last) || last == head
    last = numel(lines);
end
block = strjoin(lines(head+1:last), sprintf('\n'));
v = sscanf(block, '%4d%2d%2d:%2d%2d,%f,%f,%f,%f,%f,%f,%f,%f,%f');
v = reshape(v, 14, []).';

daysBefore = [0 31 59 90 120 151 181 212 243 273 304 334];
doy = daysBefore(v(:, 2)).' + v(:, 3);
hourOfYear = (doy - 1) * 24 + v(:, 4);
[~, order] = sort(hourOfYear);
v = v(order, :);

w.doy = doy(order);
w.hourUTC = v(:, 4);
w.T2m = v(:, 6);
w.GHI = v(:, 8);
w.DNI = v(:, 9);
w.DHI = v(:, 10);
w.WS10 = v(:, 12);
w.WD10 = v(:, 13);
if numel(w.GHI) ~= 8760
    warning('wwLoadTMY:length', 'Expected 8760 hourly rows, found %d.', numel(w.GHI));
end
end
