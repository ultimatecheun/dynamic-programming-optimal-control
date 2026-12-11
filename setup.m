function setup()
% setup - Fetch the yadpf framework and add it to the MATLAB path.
%
%   setup
%
% On the first run, downloads (or clones, when git is available) yadpf
% (https://github.com/auralius/yadpf) into third_party/yadpf. On later
% runs the download is skipped when yadpf is already there. Either way,
% the yadpf source folder is added to the MATLAB path for this session.
%
% Run this once from the repo root after a fresh clone, then run any
% example from its own folder, e.g.:
%   cd mass-damper
%   ex02_dpa_mass
%
% Run the examples from their own folder: yadpf ships example scripts
% with the same names (e.g. ex02_dpa_mass), and MATLAB finds the one in
% the current folder first.
%
% The third_party/ folder is git-ignored, so yadpf itself is never
% committed. The path change lasts for this MATLAB session only; run
% setup again after restarting MATLAB.

    repoRoot = fileparts(mfilename('fullpath'));
    thirdPartyDir = fullfile(repoRoot, 'third_party');
    yadpfDir = fullfile(thirdPartyDir, 'yadpf');
    yadpfSrcDir = fullfile(yadpfDir, 'src');
    solverFile = fullfile(yadpfSrcDir, 'yadpf_solve.m');

    if ~isfile(solverFile)
        if exist(yadpfDir, 'dir')
            % An earlier fetch stopped halfway; start clean.
            fprintf('Removing incomplete yadpf download...\n');
            rmdir(yadpfDir, 's');
        end
        if ~exist(thirdPartyDir, 'dir')
            mkdir(thirdPartyDir);
        end

        yadpfUrl = 'https://github.com/auralius/yadpf.git';
        [gitStatus, ~] = system('git --version');
        if gitStatus == 0
            fprintf('Cloning yadpf into %s ...\n', yadpfDir);
            [status, cmdout] = system(sprintf('git clone --depth 1 "%s" "%s"', yadpfUrl, yadpfDir));
            if status ~= 0
                error('setup:cloneFailed', 'Could not clone yadpf:\n%s', cmdout);
            end
        else
            fprintf('git not found; downloading yadpf as a zip instead...\n');
            zipFile = fullfile(thirdPartyDir, 'yadpf-main.zip');
            try
                websave(zipFile, 'https://github.com/auralius/yadpf/archive/refs/heads/main.zip');
            catch ME
                error('setup:downloadFailed', 'Could not download yadpf: %s', ME.message);
            end
            unzip(zipFile, thirdPartyDir);
            movefile(fullfile(thirdPartyDir, 'yadpf-main'), yadpfDir);
            delete(zipFile);
        end

        if ~isfile(solverFile)
            error('setup:fetchIncomplete', ['yadpf was fetched but %s is missing. ', ...
                'Delete %s and run setup again.'], solverFile, yadpfDir);
        end
        fprintf('yadpf fetched.\n');
    else
        fprintf('yadpf already present, skipping download.\n');
    end

    addpath(yadpfSrcDir);
    fprintf('Added to MATLAB path: %s\n', yadpfSrcDir);
end
