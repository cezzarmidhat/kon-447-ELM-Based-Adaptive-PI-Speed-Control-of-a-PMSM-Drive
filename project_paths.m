function D = project_paths()
% Adds the source folders to the path and returns the output folders.
% Outputs go under the project root. Set the environment variable
% KON447_OUT to write them somewhere else (used for clean test runs).

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'model'), fullfile(root, 'control'), ...
        fullfile(root, 'elm'), fullfile(root, 'sim'), ...
        fullfile(root, 'eval'), fullfile(root, 'viz'));

out = getenv('KON447_OUT');
if isempty(out)
    out = root;
end

D.root    = root;
D.data    = fullfile(out, 'data');
D.results = fullfile(out, 'results');
D.fig     = fullfile(out, 'results', 'figures');
D.anim    = fullfile(out, 'results', 'animation');
D.metrics = fullfile(out, 'results', 'metrics');

f = {D.data, D.results, D.fig, D.anim, D.metrics};
for i = 1:numel(f)
    if ~exist(f{i}, 'dir')
        mkdir(f{i});
    end
end

end
