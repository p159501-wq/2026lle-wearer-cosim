function fig = wearer_walk_panel(domainID)
%WEARER_WALK_PANEL 在 MATLAB 输入 2026lle 的步态周期，并观察 Gazebo 关节反馈。
%   f = wearer_walk_panel;                  % 本机 Ubuntu 虚拟机使用域 43
%   data = getappdata(f,'WearerReadTrace'); T = data(); % 显示区间内的配对采样
    arguments
        domainID (1,1) double {mustBeInteger,mustBeNonnegative,mustBeLessThan(domainID,233)} = 43
    end
    panelTag = sprintf('WearerWalkPanel_%d',domainID);
    old = findall(groot,'Type','figure','Tag',panelTag);
    if ~isempty(old), fig = old(1); figure(fig); return; end
    names = ["j_hip_r","j_knee_r","j_foot_r","j_hip_l","j_knee_l","j_foot_l"];
    titles = ["右髋","右膝","右踝","左髋","左膝","左踝"];
    source = readtable(fullfile(fileparts(mfilename('fullpath')),'wearer_default_cycle.csv'));
    template = source{:,["phase_pct",names]};
    screen = get(groot,'ScreenSize');
    sz = [min(1290,screen(3)-50),min(780,screen(4)-95)];
    fig = uifigure('Name','2026lle · 穿戴步态控制','Tag',panelTag,'Position', ...
        [max(10,round((screen(3)-sz(1))/2)),max(15,round((screen(4)-sz(2))/2)),sz], ...
        'Color',[.96 .97 .98],'Visible','off');
    main = uigridlayout(fig,[2 2],'ColumnWidth',{'0.9x','1.1x'},'RowHeight',{'1x',28}, ...
        'ColumnSpacing',12,'RowSpacing',5,'Padding',[12 10 12 7]);
    left = uigridlayout(main,[8 2],'ColumnWidth',{'1x','1x'}, ...
        'RowHeight',{30,34,'1x',32,32,27,26,48},'Padding',[2 2 2 2],'RowSpacing',5);
    left.Layout.Row=1; left.Layout.Column=1;
    head = uilabel(left,'Text','一个步态周期的目标角度','FontSize',18,'FontWeight','bold');
    head.Layout.Row=1; head.Layout.Column=[1 2];
    tip = uilabel(left,'Text','双击表格改角度（°），按 Enter 确认。每轮 1.60 秒，膝屈曲取负值。', ...
         'WordWrap','on');
    tip.Layout.Row=2; tip.Layout.Column=[1 2];
    tbl = uitable(left,'Tag','WearerCycleTable','Data',template,'ColumnName', ...
        {'相位 %','右髋 °','右膝 °','右踝 °','左髋 °','左膝 °','左踝 °'}, ...
        'RowName',{},'ColumnEditable',[false true(1,6)],'CellEditCallback',@editCycle);
    tbl.Layout.Row=3; tbl.Layout.Column=[1 2];
    tbl.ColumnWidth = '1x';
    btnApply=buttonAt('应用角度并行走','WearerApply',4,1,@(~,~) transmit(false));
    btnApply.BackgroundColor=[.08 .32 .50]; btnApply.FontColor=[1 1 1];
    buttonAt('平稳收步','WearerStop',4,2,@stopWalk);
    buttonAt('恢复内置步态并行走','WearerDefault',5,1,@(~,~) transmit(true));
    buttonAt('导出曲线数据…','WearerExport',5,2,@exportData);
    note=uilabel(left,'Text','0% 和 100% 表示同一姿态，修改其中一行会同步另一行。','WordWrap','on');
    note.Layout.Row=6; note.Layout.Column=[1 2];
    buttonAt('还原表格','WearerResetTable',7,1,@resetTable);
    buttonAt('重新连接','WearerReconnect',7,2,@connectROS);
    status=uilabel(left,'Text','正在连接 Gazebo…','WordWrap','on','FontWeight','bold','Tag','WearerStatus');
    status.Layout.Row=8; status.Layout.Column=[1 2];
    plots=uigridlayout(main,[4 2],'ColumnWidth',{'1x','1x'},'RowHeight',{24,'1x','1x','1x'}, ...
        'Padding',[2 2 2 2],'ColumnSpacing',6,'RowSpacing',5);
    plots.Layout.Row=1; plots.Layout.Column=2;
    key=uilabel(plots,'Text','关节角度（°）     蓝色虚线  目标         橙色实线  实际', ...
        'FontSize',14,'FontWeight','bold');
    key.Layout.Row=1; key.Layout.Column=[1 2];
    axs=gobjects(1,6); wanted=gobjects(1,6); actual=gobjects(1,6);
    for j=1:6
        axs(j)=uiaxes(plots); axs(j).Layout.Row=2+mod(j-1,3); axs(j).Layout.Column=1+(j>3);
        title(axs(j),titles(j)); grid(axs(j),'on'); hold(axs(j),'on');
        wanted(j)=plot(axs(j),nan,nan,'--','Color',[.03 .32 .59],'LineWidth',1.7);
        actual(j)=plot(axs(j),nan,nan,'-','Color',[.81 .32 .06],'LineWidth',1.1);
        if mod(j,3)==0, xlabel(axs(j),'Gazebo 仿真时间（s）'); end
        axs(j).Toolbar.Visible='off';
    end
    telem=uilabel(main,'Tag','WearerTelemetry','Text',sprintf('ROS 2 域 %d  ·  等待仿真数据',domainID));
    telem.Layout.Row=2; telem.Layout.Column=[1 2];
    node=[]; pub=[]; stopPub=[]; subs={}; clockTimer=[];
    nodeReady=false; connectedShown=false; closing=false; lastRx=-inf; wall=tic;
    % 两个 ROS 话题可能以不同顺序到达。只绘制同一仿真时间戳上的成对样本。
    cacheStamp=nan(128,2); cacheAngles=nan(128,6,2); cacheID=strings(128,1);
    cursor=[0 0]; lastStamp=[-inf -inf]; n=0;
    tbuf=zeros(2048,1); refs=zeros(2048,6); truth=zeros(2048,6); ids=strings(2048,1);
    viewBegin=-inf; viewEnd=inf; gait=""; wasMoving=false; pending=""; sentAt=-inf;
    appliedID=""; appliedTime=nan; newestID=""; waitingForMotion=false;
    lastDraw=-inf; lastDrawEnd=-inf;
    fig.CloseRequestFcn=@(~,~) delete(fig); fig.DeleteFcn=@dispose;
    setappdata(fig,'WearerReadTrace',@readTrace);
    setappdata(fig,'WearerLastCommandStatus',"");
    setappdata(fig,'WearerLastId',"");
    setappdata(fig,'WearerAppliedTime',nan);
    fig.Visible='on';
    clockTimer=timer('ExecutionMode','fixedSpacing','Period',0.20,'BusyMode','drop', ...
        'TimerFcn',@refresh,'Name','Wearer MATLAB plot');
    start(clockTimer);
    connectROS();

    function b=buttonAt(label,tag,row,col,handler)
        b=uibutton(left,'push','Text',label,'Tag',tag,'ButtonPushedFcn',handler);
        b.Layout.Row=row; b.Layout.Column=col;
    end

    function editCycle(~,event)
        if isempty(event.Indices), return; end
        row=event.Indices(1); col=event.Indices(2);
        if row==1, tbl.Data(end,col)=tbl.Data(1,col); end
        if row==size(tbl.Data,1), tbl.Data(1,col)=tbl.Data(end,col); end
    end

    function resetTable(~,~)
        tbl.Data=template;
        status.Text='已还原表格。点击“应用角度并行走”后发送。';
    end

    function connectROS(varargin)
        releaseROS();
        status.Text='正在发现穿戴控制器…'; drawnow limitrate
        try
            [~,suffix]=fileparts(tempname);
            suffix=regexprep(suffix,'[^A-Za-z0-9_]','_');
            node=ros2node("/matlab_wearer_"+string(suffix),domainID);
            pub=ros2publisher(node,'/wearer_walk/trajectory_command','trajectory_msgs/JointTrajectory','Reliability','reliable');
            stopPub=ros2publisher(node,'/wearer_walk/stop','std_msgs/Empty','Reliability','reliable');
            topics=["/wearer_walk/reference","/wearer_walk/joint_states"];
            for k=1:2
                subs{end+1}=ros2subscriber(node,topics(k),'sensor_msgs/JointState', ...
                    {@sample,k},'Reliability','besteffort','Depth',32);
            end
            subs{end+1}=ros2subscriber(node,'/wearer_walk/command_status','std_msgs/String',@ack, ...
                'Reliability','reliable','Durability','transientlocal','Depth',5);
            subs{end+1}=ros2subscriber(node,'/wearer_walk/gait_state','std_msgs/String',@gaitInfo, ...
                'Reliability','reliable','Depth',8);
            nodeReady=true; connectedShown=false; lastRx=-inf;
            status.Text='等待 Gazebo 穿戴模型。连接后可编辑角度并行走。';
        catch e
            releaseROS();
            status.Text=['ROS 2 连接失败。' e.message];
        end
    end

    function transmit(native)
        try
            assert(nodeReady && toc(wall)-lastRx<5 && strlength(gait)>0, ...
                'LLE:NotConnected','请启动新版 Gazebo 穿戴模型并继续物理仿真，等底部出现仿真时间。');
            [~,keyID]=fileparts(tempname); keyID=string(keyID);
            if native, data=[]; else, data=tbl.Data; end
            message=wearer_cycle_command(data,keyID);
            pending=keyID; newestID=keyID; sentAt=toc(wall); appliedTime=nan;
            setappdata(fig,'WearerAppliedTime',nan);
            setappdata(fig,'WearerLastId',keyID); setappdata(fig,'WearerLastCommandStatus',"");
            send(pub,message);
            status.Text='目标已发送，等待 Gazebo 应答。';
        catch e
            status.Text=e.message;
        end
    end

    function stopWalk(~,~)
        try
            assert(nodeReady && toc(wall)-lastRx<5 && strlength(gait)>0,'LLE:NotConnected','当前没有收到穿戴模型反馈。');
            send(stopPub,ros2message(stopPub));
            status.Text='已请求平稳收步。'; waitingForMotion=false;
        catch e
            status.Text=e.message;
        end
    end

    function ack(msg)
        if closing || strlength(pending)==0, return; end
        parts=split(strtrim(string(msg.data)));
        if numel(parts)<2 || parts(2)~=pending, return; end
        setappdata(fig,'WearerLastCommandStatus',string(msg.data));
        if parts(1)=="accepted"
            if appliedID~=pending
                status.Text='Gazebo 已接受。正在读取控制器实际采用的目标角度。';
            end
        else
            status.Text=char("Gazebo 拒绝了本次命令。"+strjoin(parts(3:end)," "));
            newestID="";
        end
        pending="";
    end

    function gaitInfo(msg)
        if closing, return; end
        next=string(msg.data);
        if ~ismember(next,["starting","walking","stopping","standing"]), return; end
        if next~="standing"
            wasMoving=true; waitingForMotion=false;
        elseif wasMoving && ~waitingForMotion && n>0 && isinf(viewEnd)
            viewEnd=tbuf(n); wasMoving=false;
        end
        gait=next;
    end

    function sample(msg,channel)
        if closing, return; end
        [found,idx]=ismember(names,string(msg.name));
        if ~all(found) || numel(msg.position)<max(idx), return; end
        q=reshape(rad2deg(double(msg.position(idx))),1,6);
        if any(~isfinite(q)), return; end
        ts=double(msg.header.stamp.sec)*1e9+double(msg.header.stamp.nanosec);
        if ts<lastStamp(channel)-5e8
            cursor(:)=0; cacheStamp(:)=nan; lastStamp(:)=-inf;
            n=0; viewBegin=-inf; viewEnd=inf; lastDrawEnd=-inf; appliedID=""; newestID="";
            gait=""; wasMoving=false; waitingForMotion=false;
        end
        if ts<=lastStamp(channel), return; end
        lastStamp(channel)=ts;
        cursor(channel)=mod(cursor(channel),size(cacheStamp,1))+1;
        at=cursor(channel); cacheStamp(at,channel)=ts; cacheAngles(at,:,channel)=q;
        if channel==1, cacheID(at)=string(msg.header.frame_id); end
        other=3-channel; match=find(cacheStamp(:,other)==ts,1);
        if isempty(match), return; end
        secs=ts*1e-9;
        if n>0 && secs<=tbuf(n), return; end
        if n>=36000
            keep=18001:n;
            if isfinite(viewEnd) && tbuf(keep(1))>viewEnd
                % 收步后保留最后一轮数据，下一条命令生效时再恢复采样。
                if strlength(newestID)==0 || appliedID==newestID
                    lastRx=toc(wall); return
                end
            end
            m=numel(keep); tbuf(1:m)=tbuf(keep); refs(1:m,:)=refs(keep,:);
            truth(1:m,:)=truth(keep,:); ids(1:m)=ids(keep); n=m;
        end
        n=n+1;
        if n>size(tbuf,1)
            tbuf(end+2048,1)=0; refs(end+2048,6)=0; truth(end+2048,6)=0; ids(end+2048,1)="";
        end
        rows=[at at]; rows(other)=match;
        tbuf(n)=secs; refs(n,:)=cacheAngles(rows(1),:,1); truth(n,:)=cacheAngles(rows(2),:,2);
        ids(n)=cacheID(rows(1)); lastRx=toc(wall);
        if ids(n)==newestID && strlength(newestID)>0 && appliedID~=newestID
            appliedID=newestID; appliedTime=secs; viewBegin=secs; viewEnd=inf; lastDrawEnd=-inf;
            waitingForMotion=(gait=="standing"); wasMoving=~waitingForMotion;
            status.Text=sprintf('目标已用于关节控制，首帧仿真时间 %.3f s。',appliedTime);
            setappdata(fig,'WearerAppliedTime',appliedTime);
        end
    end

    function refresh(~,~)
        if closing || ~isvalid(fig), return; end
        now=toc(wall);
        if strlength(pending)>0 && now-sentAt>8
            status.Text='Gazebo 尚未确认。请检查虚拟机和仿真播放状态。';
        end
        if ~nodeReady || now-lastRx>3 || n==0
            telem.Text=sprintf('ROS 2 域 %d  ·  等待 Gazebo 数据；请检查模型窗口和播放按钮。',domainID); return
        end
        labels=["站立","起步","行走","收步"];
        mapped=labels(["standing","starting","walking","stopping"]==gait);
        if isempty(mapped), mapped="等待步态控制接口"; end
        if strlength(gait)>0 && ~connectedShown && strlength(newestID)==0
            status.Text='穿戴模型已连接。编辑角度后点击“应用角度并行走”。'; connectedShown=true;
        end
        if isfinite(viewEnd), mode="已保留本轮曲线"; else, mode="实时曲线"; end
        telem.Text=sprintf('ROS 2 域 %d  ·  %s  ·  Gazebo %.2f s  ·  %s',domainID,mapped,tbuf(n),mode);
        finish=min(tbuf(n),viewEnd);
        if finish==lastDrawEnd && viewBegin==lastDraw, return; end
        base=viewBegin;
        if ~isfinite(base), base=max(tbuf(1),finish-20); end
        show=find(tbuf(1:n)>=base & tbuf(1:n)<=finish);
        if isempty(show), return; end
        % 原始数据用于导出；绘图限点数以保持编辑表格时界面流畅。
        step=max(1,ceil(numel(show)/900)); show=show(1:step:end);
        for k=1:6
            wanted(k).XData=tbuf(show); wanted(k).YData=refs(show,k);
            actual(k).XData=tbuf(show); actual(k).YData=truth(show,k);
            xlim(axs(k),[base max(base+1,finish)]);
        end
        lastDraw=viewBegin; lastDrawEnd=finish;
    end

    function T=readTrace()
        sel=find(tbuf(1:n)>=viewBegin & tbuf(1:n)<=viewEnd);
        if ~isfinite(viewBegin) && ~isempty(sel)
            sel=sel(tbuf(sel)>=tbuf(sel(end))-20);
        end
        T=array2table([tbuf(sel),refs(sel,:),truth(sel,:)],'VariableNames', ...
            ["sim_time_s",names+"_target_deg",names+"_actual_deg"]);
        T.command_id=ids(sel);
    end

    function exportData(~,~)
        T=readTrace();
        if isempty(T), status.Text='尚无同一仿真时间的目标与反馈样本。'; return; end
        [f,p]=uiputfile('*.csv','导出已显示的目标和实际角度','wearer_joint_angles.csv');
        if isequal(f,0), return; end
        try
            writetable(T,fullfile(p,f)); status.Text=sprintf('已导出 %d 个配对样本。',height(T));
        catch e, status.Text=e.message;
        end
    end

    function releaseROS()
        nodeReady=false; gait="";
        for v=[subs,{pub,stopPub,node}]
            if ~isempty(v{1})
                try, delete(v{1}); catch, end
            end
        end
        subs={}; node=[]; pub=[]; stopPub=[];
    end

    function dispose(~,~)
        closing=true;
        if ~isempty(clockTimer) && isvalid(clockTimer), stop(clockTimer); delete(clockTimer); end
        releaseROS();
    end
end
