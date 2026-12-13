function wwSaveFig(f, file)
%WWSAVEFIG Save a figure as PNG and close it.
if exist('theme', 'file') == 2 || exist('theme', 'builtin') == 5
    theme(f, 'light');            % MATLAB Online may use the dark theme: black lines vanish
end
if exist('exportgraphics', 'file') == 2 || exist('exportgraphics', 'builtin') == 5
    exportgraphics(f, file, 'Resolution', 150);
else
    print(f, file, '-dpng', '-r150');
end
close(f);
end
