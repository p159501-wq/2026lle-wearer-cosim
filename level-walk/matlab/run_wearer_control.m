% 在 Windows MATLAB 编辑器中点击“运行”，打开 Gazebo 穿戴模型和角度面板。
wearerPanelDir = fileparts(mfilename('fullpath'));
addpath(wearerPanelDir);
wearerLauncher = fullfile(fileparts(wearerPanelDir),'Start-Wearer-Walk.cmd');
if ispc && isfile(wearerLauncher)
    [wearerExitCode,wearerMessage] = system(['"',wearerLauncher,'"']);
    if wearerExitCode ~= 0
        warning('LLE:Launch','Gazebo 启动器返回 %d。%s',wearerExitCode,wearerMessage);
    end
end
wearer_walk_panel(43);
