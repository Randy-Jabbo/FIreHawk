function firehawk_savefig(fig, name)
%FIREHAWK_SAVEFIG  Save a figure to graphs/ as PNG (200 dpi) and PDF (vector).
%   firehawk_savefig(fig, 'power_required')
%   A failed save prints a note and does not stop the run.
if exist('OCTAVE_VERSION', 'builtin'), return, end
if ~exist('graphs', 'dir'), mkdir('graphs'); end
try
    drawnow;                 % let MATLAB finish drawing before it saves
    exportgraphics(fig, fullfile('graphs', [name '.png']), 'Resolution', 200, 'BackgroundColor', 'current');
    exportgraphics(fig, fullfile('graphs', [name '.pdf']), 'ContentType', 'vector', 'BackgroundColor', 'current');
catch save_err
    fprintf('NOTE: could not save graphs/%s (%s). Results above are not affected.\n', name, save_err.message);
end
end
