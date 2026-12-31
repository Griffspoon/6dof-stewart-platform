% Stewart_Platform_Cartesian_Neutral_V7.m
% Run after uploading Stewart_Platform_Cartesian_Neutral_V7.ino.
% Close Arduino Serial Monitor, then connect to the Uno (default COM4).
% The visualizer renders telemetry from AFTER the Arduino applied each command.
% It depicts commanded pose, NOT actual sensor-measured position. The platform
% geometry is the same provisional flipped-mount CAD model as the firmware.
StewartPlatformLiveMain();

function StewartPlatformLiveMain()
    % Initial offline model, updated with live geometry on SYNC ON.
    model = buildModel([10.2 22 110.5 115.552]);
    sp = [];
    pollTimer = [];
    rxBuffer = '';
    syncReady = false;
    gotGeometry = false;
    gotNeutral = false;
    gotReference = false;
    savedNeutral = 1500*ones(1,6); % legacy electrical baseline
    savedReference = zeros(1,6); % CAD-relative saved Cartesian pose
    trimLimits=[5 5 5 3 3 3];
    requestedPose=zeros(1,6);
    sentTrim=zeros(1,6);
    trimActive=false; trimPending=false; trimCancelling=false;
    trimSendClock=tic;
    showScalePct=100;
    pingClock = tic;
    connectClock = tic;
    handshakeWarned = false;
    latestPose = zeros(1,6);
    latestPulse = 1500*ones(1,6);
    latestKind = 'H';
    latestFrame = 0;
    packetPending = false;

    fig = uifigure('Name','Stewart Platform | Live Show + Cartesian Neutral','Position',[100 80 1200 740], ...
        'Color',[0.97 0.98 0.99]);
    fig.CloseRequestFcn = @onClose;
    layout = uigridlayout(fig,[1 2]);
    layout.ColumnWidth = {'1x',365};
    layout.Padding = [12 12 12 12];
    layout.ColumnSpacing = 12;

    ax = uiaxes(layout);
    ax.Layout.Column = 1;
    hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    ax.Color = [0.96 0.97 0.98];
    xlabel(ax,'X (mm)'); ylabel(ax,'Y (mm)'); zlabel(ax,'Z (mm)');
    title(ax,'LIVE COMMANDED POSE  |  FLIPPED MOUNT');
    xlim(ax,[-125 125]); ylim(ax,[-125 125]); zlim(ax,[-15 155]);
    view(ax,42,32); camproj(ax,'orthographic');
    try
        ax.Interactions = [rotateInteraction zoomInteraction];
    catch
        % Older MATLAB versions can use the default axes interactions.
    end
    axis(ax,'vis3d');

    % Same simplified hexagonal CAD plates and effective crank geometry as
    % stewart_platform_IK_flipped.m.
    h = [cosd((0:60:300).'), sind((0:60:300).')];
    baseTop = [63.452994616*h, zeros(6,1)];
    baseBottom = [75*h, -10*ones(6,1)];
    platePatch(ax,baseTop,baseBottom,[0.43 0.48 0.54]);
    topLocal = [86.602540378*h, zeros(6,1)];
    topBottomLocal = topLocal-[0 0 10];
    topPatch = platePatch(ax,topLocal,topBottomLocal,[0.14 0.52 0.84]);
    colors = [0.80 0.25 0.19; 0.66 0.43 0.07; 0.18 0.62 0.36; ...
              0.06 0.50 0.69; 0.36 0.30 0.77; 0.79 0.24 0.55];
    rods = gobjects(6,1); horns = gobjects(6,1); labels = gobjects(6,1);
    for i=1:6
        rods(i) = plot3(ax,nan,nan,nan,'-','LineWidth',3,'Color',colors(i,:), ...
            'Marker','o','MarkerSize',5,'MarkerFaceColor',colors(i,:));
        horns(i) = plot3(ax,nan,nan,nan,'-','LineWidth',6,'Color',0.72*colors(i,:), ...
            'Marker','o','MarkerSize',5,'MarkerFaceColor',0.72*colors(i,:));
        labels(i)=text(ax,0,0,0,sprintf('S%d',i),'Color',colors(i,:), ...
            'FontWeight','bold','FontSize',10);
    end
    topCenter=plot3(ax,nan,nan,nan,'o','MarkerSize',7,'MarkerFaceColor',[0.1 0.3 0.6], ...
        'MarkerEdgeColor','w');
    % Fixed base coordinate triad, origin at base top.
    quiver3(ax,0,0,0,30,0,0,0,'Color',[0.75 0.15 0.12],'LineWidth',1.4);
    quiver3(ax,0,0,0,0,30,0,0,'Color',[0.12 0.55 0.18],'LineWidth',1.4);
    quiver3(ax,0,0,0,0,0,30,0,'Color',[0.10 0.29 0.78],'LineWidth',1.4);

    tabs=uitabgroup(layout);
    tabs.Layout.Column=2;
    showTab=uitab(tabs,'Title','Live show');
    trimTab=uitab(tabs,'Title','Neutral trim');
    controls = uigridlayout(showTab,[10 2]);
    controls.ColumnWidth = {'1x','1x'};
    controls.RowHeight = {32,54,34,38,38,38,32,82,'1x',58};
    controls.Padding=[7 7 7 7];
    controls.RowSpacing=9;
    heading=uilabel(controls,'Text','Live show controller','FontWeight','bold','FontSize',18);
    heading.Layout.Row=1; heading.Layout.Column=[1 2];
    statusLabel=uilabel(controls,'Text','Disconnected. Close Arduino Serial Monitor before connecting.', ...
        'WordWrap','on','FontColor',[0.33 0.38 0.44]);
    statusLabel.Layout.Row=2; statusLabel.Layout.Column=[1 2];
    portEdit=uieditfield(controls,'text','Value','COM4','Tooltip','Enter the Arduino Uno serial port.');
    portEdit.Layout.Row=3; portEdit.Layout.Column=1;
    connectButton=uibutton(controls,'push','Text','Connect','ButtonPushedFcn',@onConnect);
    connectButton.Layout.Row=3; connectButton.Layout.Column=2;
    show1=uibutton(controls,'push','Text','SHOW 1 | Smooth','Enable','off', ...
        'ButtonPushedFcn',@(~,~)sendCommand('SHOW 1'));
    show1.Layout.Row=4; show1.Layout.Column=1;
    show2=uibutton(controls,'push','Text','SHOW 2 | Fast','Enable','off', ...
        'BackgroundColor',[0.14 0.40 0.75],'FontColor',[1 1 1], ...
        'ButtonPushedFcn',@(~,~)sendCommand('SHOW 2'));
    show2.Layout.Row=4; show2.Layout.Column=2;
    stopButton=uibutton(controls,'push','Text','STOP / HOLD','Enable','off', ...
        'BackgroundColor',[0.77 0.20 0.18],'FontColor',[1 1 1], ...
        'ButtonPushedFcn',@(~,~)sendCommand('STOP'));
    stopButton.Layout.Row=5; stopButton.Layout.Column=1;
    neutralButton=uibutton(controls,'push','Text','NEUTRAL','Enable','off', ...
        'ButtonPushedFcn',@(~,~)sendCommand('NEUTRAL'));
    neutralButton.Layout.Row=5; neutralButton.Layout.Column=2;
    offButton=uibutton(controls,'push','Text','Release torque','Enable','off','ButtonPushedFcn',@onOff);
    offButton.Layout.Row=6; offButton.Layout.Column=1;
    disconnectButton=uibutton(controls,'push','Text','Disconnect','Enable','off','ButtonPushedFcn',@onDisconnect);
    disconnectButton.Layout.Row=6; disconnectButton.Layout.Column=2;
    frameLabel=uilabel(controls,'Text','Awaiting telemetry','FontWeight','bold','FontSize',13);
    frameLabel.Layout.Row=7; frameLabel.Layout.Column=[1 2];
    poseLabel=uilabel(controls,'Text','X = 0.00 mm','FontName','Consolas','FontSize',13,'WordWrap','on');
    poseLabel.Layout.Row=8; poseLabel.Layout.Column=[1 2];
    pulseTable=uitable(controls,'ColumnName',{'Servo','Horn (deg)','Pulse (us)'}, ...
        'ColumnWidth',{53,88,88},'RowName',{},'ColumnEditable',[false false false]);
    pulseTable.Layout.Row=9; pulseTable.Layout.Column=[1 2];
    note=uilabel(controls,'Text',['CAD-based commanded pose, not measured feedback. ' ...
        'Keep the platform supported if releasing torque or disconnecting.'], ...
        'WordWrap','on','FontColor',[0.33 0.38 0.44],'FontSize',11);
    note.Layout.Row=10; note.Layout.Column=[1 2];

    trimLayout=uigridlayout(trimTab,[13 3]);
    trimLayout.ColumnWidth={39,'1x',78};
    trimLayout.RowHeight={30,55,36,39,46,46,46,46,46,46,38,38,'1x'};
    trimLayout.Padding=[6 6 6 6]; trimLayout.RowSpacing=7;
    trimHeading=uilabel(trimLayout,'Text','Teach platform neutral','FontSize',18,'FontWeight','bold');
    trimHeading.Layout.Row=1; trimHeading.Layout.Column=[1 3];
    trimStatus=uilabel(trimLayout,'Text','Connect on the Live show tab first.', ...
        'WordWrap','on','FontColor',[.33 .38 .44]);
    trimStatus.Layout.Row=2; trimStatus.Layout.Column=[1 3];
    trimBegin=uibutton(trimLayout,'push','Text','Begin trim','Enable','off','ButtonPushedFcn',@onBeginTrim);
    trimBegin.Layout.Row=3; trimBegin.Layout.Column=[1 2];
    trimStop=uibutton(trimLayout,'push','Text','STOP','Enable','off','BackgroundColor',[.77 .20 .18], ...
        'FontColor',[1 1 1],'ButtonPushedFcn',@(~,~)sendCommand('STOP'));
    trimStop.Layout.Row=3; trimStop.Layout.Column=3;
    trimKey=uilabel(trimLayout,'Text','Saved CAD pose: [0 0 0] mm / [0 0 0] deg', ...
        'WordWrap','on','FontSize',11,'FontColor',[.33 .38 .44]);
    trimKey.Layout.Row=4; trimKey.Layout.Column=[1 3];
    trimSliders=gobjects(6,1); trimReadout=gobjects(6,1);
    axisNames={'X','Y','Z','Rx','Ry','Rz'};
    for i=1:6
        lab=uilabel(trimLayout,'Text',axisNames{i},'FontWeight','bold','FontColor',colors(i,:));
        lab.Layout.Row=4+i; lab.Layout.Column=1;
        lim=trimLimits(i);
        trimSliders(i)=uislider(trimLayout,'Limits',[-lim lim],'Value',0, ...
            'MajorTicks',[-lim 0 lim],'MinorTicks',[],'Enable','off', ...
            'ValueChangingFcn',@(src,event)onTrimSlider(i,event.Value,false), ...
            'ValueChangedFcn',@(src,event)onTrimSlider(i,event.Value,true));
        trimSliders(i).Layout.Row=4+i; trimSliders(i).Layout.Column=2;
        unit=' mm'; if i>3, unit=' deg'; end
        trimReadout(i)=uilabel(trimLayout,'Text',['+0.00' unit],'FontName','Consolas','FontSize',11);
        trimReadout(i).Layout.Row=4+i; trimReadout(i).Layout.Column=3;
    end
    saveTrimButton=uibutton(trimLayout,'push','Text','Set as neutral','Enable','off', ...
        'BackgroundColor',[.14 .40 .75],'FontColor',[1 1 1],'ButtonPushedFcn',@onSaveTrim);
    saveTrimButton.Layout.Row=11; saveTrimButton.Layout.Column=[1 2];
    cancelTrimButton=uibutton(trimLayout,'push','Text','Cancel','Enable','off','ButtonPushedFcn',@onCancelTrim);
    cancelTrimButton.Layout.Row=11; cancelTrimButton.Layout.Column=3;
    resetTrimButton=uibutton(trimLayout,'push','Text','Reset saved neutral (OFF first)', ...
        'Enable','off','ButtonPushedFcn',@onResetTrim);
    resetTrimButton.Layout.Row=12; resetTrimButton.Layout.Column=[1 3];
    trimNote=uilabel(trimLayout,'Text',['Move the top plate with coordinated XYZ/rotation sliders. ' ...
        'Readouts show applied offsets from the saved neutral. Set as neutral keeps the pose and zeros the sliders. ' ...
        'Saved in Arduino EEPROM.'], ...
        'WordWrap','on','FontSize',11,'FontColor',[.33 .38 .44]);
    trimNote.Layout.Row=13; trimNote.Layout.Column=[1 3];

    pollTimer=timer('ExecutionMode','fixedRate','Period',0.025,'BusyMode','drop', ...
        'TimerFcn',@onPoll,'Name','StewartLiveSerial');
    renderPose(zeros(1,6),1500*ones(1,6),'H',0);

    function setStatus(message,color)
        if ~isvalid(fig), return; end
        statusLabel.Text=char(message);
        statusLabel.FontColor=color;
        trimStatus.Text=char(message); trimStatus.FontColor=color;
    end
    function updateControls()
        connected=~isempty(sp);
        ready=connected && syncReady && gotGeometry && gotNeutral && gotReference;
        if connected
            connectButton.Enable='off'; disconnectButton.Enable='on'; portEdit.Enable='off';
        else
            connectButton.Enable='on'; disconnectButton.Enable='off'; portEdit.Enable='on';
        end
        if ready && ~trimActive && ~trimPending, en='on'; else, en='off'; end
        show1.Enable=en; show2.Enable=en; neutralButton.Enable=en;
        trimBegin.Enable=en; resetTrimButton.Enable=en;
        if ready, offButton.Enable='on'; else, offButton.Enable='off'; end
        if ready && trimActive && ~trimCancelling && ~trimPending, trimEn='on'; else, trimEn='off'; end
        for i=1:6, trimSliders(i).Enable=trimEn; end
        saveTrimButton.Enable=trimEn; cancelTrimButton.Enable=trimEn;
        % STOP is kept available whenever the serial port is open.
        if connected, stopButton.Enable='on'; trimStop.Enable='on';
        else, stopButton.Enable='off'; trimStop.Enable='off'; end
    end
    function onConnect(~,~)
        if ~isempty(sp), return; end
        setStatus('Opening serial port; the Arduino may reset.',[0.12 0.36 0.64]);
        drawnow;
        try
            sp=serialport(strtrim(portEdit.Value),115200,'Timeout',0.2);
            configureTerminator(sp,'LF');
            updateControls();
            pause(2.0); % Uno auto-reset after opening its serial port
            flush(sp);
            rxBuffer=''; syncReady=false; gotGeometry=false; gotNeutral=false; gotReference=false; handshakeWarned=false;
            trimActive=false; trimPending=false; trimCancelling=false;
            packetPending=false;
            writeline(sp,'SYNC ON');
            pingClock=tic; connectClock=tic;
            setStatus('Waiting for the V7 Cartesian sync handshake...',[0.12 0.36 0.64]);
            start(pollTimer);
        catch err
            sp=[]; updateControls();
            setStatus(['Connection failed: ' err.message],[0.75 0.18 0.18]);
        end
    end
    function sendCommand(cmd)
        if isempty(sp), return; end
        if ~strcmp(cmd,'STOP') && ~(syncReady && gotGeometry && gotNeutral && gotReference), return; end
        try
            writeline(sp,cmd);
            if startsWith(cmd,'SHOW')
                setStatus(['Requested ' cmd '. Waiting for Arduino path check...'],[0.12 0.36 0.64]);
                frameLabel.Text='Checking motion path...';
            elseif strcmp(cmd,'STOP')
                setStatus('STOP sent; waiting for Arduino acknowledgement.',[0.65 0.28 0.13]);
            else
                setStatus([cmd ' sent. Waiting for Arduino response.'],[0.12 0.36 0.64]);
            end
        catch err
            setStatus(['Serial write failed: ' err.message],[0.75 0.18 0.18]);
        end
    end
    function onBeginTrim(~,~)
        if isempty(sp) || trimActive || trimPending, return; end
        answer=uiconfirm(fig,['Support the platform near its existing neutral. ' ...
            'The sliders move the complete top plate through inverse kinematics.'], ...
            'Begin neutral trim','Options',{'Begin','Cancel'},'DefaultOption',2,'CancelOption',2);
        if ~strcmp(answer,'Begin'), return; end
        trimPending=true; updateControls();
        sendCommand('TRIM BEGIN');
    end
    function onTrimSlider(i,value,final)
        if isempty(sp) || ~trimActive || trimCancelling || trimPending, return; end
        v=max(-trimLimits(i),min(trimLimits(i),round(value*10)/10));
        requestedPose(i)=v;
        if final, trimSliders(i).Value=v; end
        if all(abs(sentTrim-requestedPose)<0.00001), return; end
        if final || toc(trimSendClock)>=0.10
            try
                writeline(sp,sprintf('TRIMPOSE %.2f %.2f %.2f %.2f %.2f %.2f',requestedPose));
                sentTrim=requestedPose; trimSendClock=tic;
            catch err
                setStatus(['Trim command failed: ' err.message],[.75 .18 .18]);
            end
        end
    end
    function setTrimSliders(values)
        requestedPose=values; sentTrim=values;
        for i=1:6, trimSliders(i).Value=max(-trimLimits(i),min(trimLimits(i),values(i))); end
    end
    function onSaveTrim(~,~)
        if ~trimActive || trimCancelling || trimPending, return; end
        if any(abs(latestPose-requestedPose)>0.015)
            setStatus('Wait for the platform to reach the slider targets before saving.',[.65 .28 .13]);
            return;
        end
        trimPending=true; updateControls(); sendCommand('TRIM SAVE');
    end
    function onCancelTrim(~,~)
        if ~trimActive || trimCancelling || trimPending, return; end
        trimCancelling=true; updateControls(); sendCommand('TRIM CANCEL');
    end
    function onResetTrim(~,~)
        answer=uiconfirm(fig,'Reset the saved Cartesian reference to the original CAD neutral? Outputs must be OFF first.', ...
            'Reset saved neutral','Options',{'Reset','Cancel'},'DefaultOption',2,'CancelOption',2);
        if strcmp(answer,'Reset'),sendCommand('TRIM RESET');end
    end
    function onOff(~,~)
        answer=uiconfirm(fig,'OFF releases the servo holding torque. Support the platform first.', ...
            'Release holding torque','Options',{'Release','Cancel'},'DefaultOption',2,'CancelOption',2);
        if strcmp(answer,'Release'), sendCommand('OFF'); end
    end
    function onDisconnect(~,~)
        if isempty(sp), return; end
        answer=uiconfirm(fig,'Support the platform before disconnecting. STOP will be sent; closing the serial port may reset the board.', ...
            'Disconnect','Options',{'Disconnect','Cancel'},'DefaultOption',2,'CancelOption',2);
        if strcmp(answer,'Disconnect'), disconnectPort(); end
    end
    function disconnectPort()
        if ~isempty(pollTimer) && isvalid(pollTimer) && strcmp(pollTimer.Running,'on')
            stop(pollTimer);
        end
        if ~isempty(sp)
            try
                writeline(sp,'STOP'); pause(0.08);
                writeline(sp,'SYNC OFF'); pause(0.08);
            catch
                % If communications failed, firmware heartbeat will stop motion.
            end
        end
        sp=[]; syncReady=false; gotGeometry=false; gotNeutral=false; gotReference=false; rxBuffer='';
        trimActive=false; trimPending=false; trimCancelling=false;
        updateControls();
        setStatus('Disconnected. Last commanded pose retained in visualization.',[0.33 0.38 0.44]);
    end
    function onClose(~,~)
        if ~isempty(sp)
            answer=uiconfirm(fig,'Support the platform before closing. STOP will be sent; serial close may reset the board.', ...
                'Close live show','Options',{'Close','Cancel'},'DefaultOption',2,'CancelOption',2);
            if ~strcmp(answer,'Close'), return; end
        end
        disconnectPort();
        if ~isempty(pollTimer) && isvalid(pollTimer), delete(pollTimer); end
        delete(fig);
    end
    function onPoll(~,~)
        if isempty(sp) || ~isvalid(fig), return; end
        try
            if toc(pingClock)>0.40
                writeline(sp,'PING'); pingClock=tic;
            end
            n=sp.NumBytesAvailable;
            if n>0
                raw=read(sp,n,'uint8');
                rxBuffer=[rxBuffer char(raw(:).')]; %#ok<AGROW>
                eol=find(rxBuffer==char(10),1);
                while ~isempty(eol)
                    line=strtrim(rxBuffer(1:eol-1));
                    rxBuffer=rxBuffer(eol+1:end);
                    if ~isempty(line), processLine(line); end
                    eol=find(rxBuffer==char(10),1);
                end
                if numel(rxBuffer)>1000, rxBuffer=''; end
            end
            % Render just the newest applied command; skip obsolete drawing
            % frames instead of allowing a visualization backlog.
            if packetPending
                packetPending=false;
                renderPose(latestPose,latestPulse,latestKind,latestFrame);
            end
            if ~(syncReady && gotGeometry && gotNeutral && gotReference) && toc(connectClock)>5 && ~handshakeWarned
                handshakeWarned=true;
                setStatus('No V7 handshake. Upload Cartesian Neutral V7, close Serial Monitor, then reconnect.',[0.75 0.18 0.18]);
            end
            drawnow limitrate nocallbacks;
        catch err
            % Keep the serial connection if a transient drawing error occurs.
            setStatus(['Live receive error: ' err.message],[0.75 0.18 0.18]);
        end
    end
    function processLine(line)
        if startsWith(line,'T,')
            fields=strsplit(line,',');
            if numel(fields)~=15, return; end
            v=str2double(fields(3:end));
            if any(~isfinite(v)) || numel(v)~=13, return; end
            latestKind=fields{2}; latestFrame=v(1);
            latestPose=v(2:7)/1000; latestPulse=v(8:13);
            packetPending=true;
            return;
        elseif startsWith(line,'N,')
            fields=strsplit(line,',');
            if numel(fields)~=7, return; end
            values=str2double(fields(2:7));
            if all(isfinite(values)) && all(values>=1450 & values<=1550)
                savedNeutral=values; gotNeutral=true;
                updateControls();
            end
            return;
        elseif startsWith(line,'B,')
            fields=strsplit(line,',');
            if numel(fields)~=7, return; end
            values=str2double(fields(2:7))/1000;
            if all(isfinite(values))
                savedReference=values; gotReference=true;
                trimKey.Text=sprintf('Saved CAD pose: [%+.2f %+.2f %+.2f] mm\n[%+.2f %+.2f %+.2f] deg',values);
                if ~trimActive, setTrimSliders(zeros(1,6)); end
                updateControls();
            end
            return;
        elseif startsWith(line,'G,')
            fields=strsplit(line,',');
            if numel(fields)~=5, return; end
            g=str2double(fields(2:5))/1000;
            if all(isfinite(g))
                model=buildModel(g);
                gotGeometry=true;
                renderPose(latestPose,latestPulse,latestKind,latestFrame);
                updateControls();
            end
            return;
        end
        fprintf('[Arduino] %s\n',line);
        if strcmp(line,'SYNC READY V3')
            syncReady=true;
            updateControls();
            if gotGeometry && gotNeutral && gotReference
                previewNeutral();
                setStatus('Connected. Ready to show or teach neutral.',[0.10 0.52 0.29]);
                frameLabel.Text='Ready | saved neutral preview';
            end
        elseif startsWith(line,'TRIM READY')
            trimActive=true; trimPending=false; trimCancelling=false;
            if strcmp(latestKind,'R'), setTrimSliders(latestPose); else, setTrimSliders(zeros(1,6)); end
            updateControls();
            setStatus('Trim active. Move the top plate in X/Y/Z or rotation.',[.10 .52 .29]);
        elseif startsWith(line,'TRIM SAVED')
            trimActive=false; trimPending=false; trimCancelling=false;
            setTrimSliders(zeros(1,6));
            setStatus('Pose saved to EEPROM. Sliders zeroed; ready for SHOW.',[.10 .52 .29]);
            updateControls();
        elseif startsWith(line,'TRIM CANCELLED')
            trimActive=false; trimPending=false; trimCancelling=false;
            setTrimSliders(zeros(1,6)); updateControls();
            setStatus('Trim cancelled; saved neutral restored.',[.10 .52 .29]);
        elseif startsWith(line,'TRIM RESET:')
            setTrimSliders(zeros(1,6)); previewNeutral(); updateControls();
            setStatus('Saved pose reset to CAD neutral. Outputs remain OFF.',[.10 .52 .29]);
        elseif contains(line,'TRIM rejected')
            trimPending=false; trimCancelling=false; setTrimSliders(latestPose); updateControls();
            setStatus(line,[.75 .18 .18]);
        elseif contains(line,'TRIM blocked') || contains(line,'TRIM wait') || contains(line,'TRIM reset blocked')
            trimPending=false; trimCancelling=false; updateControls();
            setStatus(line,[.75 .18 .18]);
        elseif contains(line,'SHOW scale:') || contains(line,'DEMO scale:')
            if contains(line,'SHOW scale:')
                v=sscanf(line,'SHOW scale: %f%%');
                if ~isempty(v), showScalePct=v(1); end
            end
            setStatus(line,[.12 .36 .64]);
        elseif contains(line,'Checking entire SHOW')
            setStatus(line,[0.12 0.36 0.64]);
        elseif contains(line,'SHOW COMPLETE')
            setStatus('Show completed. Platform commanded to hold neutral.',[0.10 0.52 0.29]);
        elseif contains(line,'started.') || contains(line,'starting:')
            setStatus(line,[0.10 0.52 0.29]);
        elseif contains(line,'Holding last commanded')
            if trimActive, trimPending=false; trimCancelling=false; setTrimSliders(latestPose); updateControls(); end
            setStatus('STOP acknowledged. Holding last commanded pose.',[0.65 0.28 0.13]);
        elseif contains(line,'FAULT') || contains(line,'rejected') || contains(line,'blocked') || contains(line,'TIMEOUT')
            setStatus(line,[0.75 0.18 0.18]);
        elseif contains(line,'Pulses OFF')
            trimActive=false; trimPending=false; trimCancelling=false; setTrimSliders(zeros(1,6)); updateControls();
            setStatus('Servo pulses OFF; platform is not actively held.',[0.65 0.28 0.13]);
        elseif contains(line,'Reached commanded pose')
            if ~contains(statusLabel.Text,'Show')
                setStatus('Commanded pose reached.',[0.10 0.52 0.29]);
            end
        end
    end
    function previewNeutral()
        [a,~,~,ok]=solveModel(model,savedReference);
        if ok
            predicted=round(savedNeutral+[1 -1 1 -1 1 -1].*(2000/270).*a.');
            latestPose=zeros(1,6); latestPulse=predicted; latestKind='H';
            renderPose(latestPose,latestPulse,'H',0);
        end
    end
    function renderPose(p,us,kind,frame)
        absPose=p+savedReference;
        [angles,upper,lower,ok]=solveModel(model,absPose);
        if ~ok
            setStatus('Geometry cannot render the reported pose. Check model and firmware.',[0.75 0.18 0.18]);
            return;
        end
        R=rotation(absPose(4:6));
        center=model.reference+absPose(1:3);
        totalR=R*model.neutralRotation;
        top=topLocal*totalR.'+center;
        underside=topBottomLocal*totalR.'+center;
        topPatch.Vertices=[top;underside];
        set(topCenter,'XData',center(1),'YData',center(2),'ZData',center(3));
        for i=1:6
            set(rods(i),'XData',[lower(i,1) upper(i,1)], ...
                'YData',[lower(i,2) upper(i,2)],'ZData',[lower(i,3) upper(i,3)]);
            c=model.centers(i,:);
            set(horns(i),'XData',[c(1) lower(i,1)], ...
                'YData',[c(2) lower(i,2)],'ZData',[c(3) lower(i,3)]);
            labels(i).Position=c+[0 0 6];
        end
        poseLabel.Text=sprintf('X  %+6.2f mm   Rx %+5.2f deg\nY  %+6.2f mm   Ry %+5.2f deg\nZ  %+6.2f mm   Rz %+5.2f deg',p(1),p(4),p(2),p(5),p(3),p(6));
        pulseTable.Data=[num2cell((1:6).'),num2cell(round(angles(:),2)),num2cell(us(:))];
        for i=1:6
            unit=' mm'; if i>3, unit=' deg'; end
            trimReadout(i).Text=sprintf('%+.2f%s',p(i),unit);
        end
        if strcmp(kind,'R')
            frameLabel.Text='Trim active | coordinated commanded pose';
        elseif strcmp(kind,'S')
            stages={'XY orbit','Heave','Coning tilt','Yaw sweep','Six-axis swirl'};
            k=min(5, floor(frame/200)+1);
            if frame>=1000
                frameLabel.Text='SHOW complete | neutral';
            else
                frameLabel.Text=sprintf('%s | %d / 1000 | %.0f%%',stages{k},frame,showScalePct);
            end
        elseif strcmp(kind,'M')
            frameLabel.Text=sprintf('Coordinated move | step %d',frame);
        elseif isempty(sp)
            frameLabel.Text='Offline neutral preview';
        else
            frameLabel.Text='Commanded hold / neutral';
        end
    end
end

function m=buildModel(g)
    % The firmware sends shift, R, rod length, neutral Z (mm).
    shift=g(1); radius=g(2); rod=g(3); neutralZ=g(4);
    old=[87.390892,25.138346,18.9; -21.925,88.251905,18.9; ...
        -65.465892,63.113560,18.9; -65.465892,-63.113560,18.9; ...
        -21.925,-88.251905,18.9; 87.390892,-25.138346,18.9];
    axisVec=[.866025404,.5,0; 0,1,0; -.866025404,.5,0; ...
        -.866025404,-.5,0; 0,-1,0; .866025404,-.5,0];
    lowerOld=[95.447787,11.183395,33.878177; -40.704909,88.251905,30.359277; ...
        -56.974657,77.820810,32.885553; -56.974657,-77.820810,32.885553; ...
        -40.704909,-88.251905,30.359277; 95.447787,-11.183395,33.878177];
    upperOffsets=[49.737591,72.919873,-4.593634; 38.340857,79.5,-4.686786; ...
        -87.955849,6.580127,-5.719079; -87.955849,-6.580127,-5.719079; ...
        38.340857,-79.5,-4.686786; 49.737591,-72.919873,-4.593634];
    reference=[-3.863,0,neutralZ];
    lengths=rod*ones(6,1);
    shiftSign=[1;-1;1;-1;1;-1];
    C=old+shift*shiftSign.*cross(repmat([0 0 1],6,1),axisVec,2);
    U0=lowerOld-old;
    U0=U0-dot(U0,axisVec,2).*axisVec;
    U0=radius*U0./vecnorm(U0,2,2);
    V0=cross(axisVec,U0,2);
    D=upperOffsets+reference-C;
    a=dot(D,U0,2); b=dot(D,V0,2);
    rhs=(dot(D,D,2)+dot(U0,U0,2)-lengths.^2)/2;
    amp=hypot(a,b);
    assert(all(amp>1e-4 & abs(rhs)<0.995*amp),'Model cannot close at neutral.');
    mid=atan2d(b,a); delta=acosd(rhs./amp);
    candidates=atan2d(sind([mid+delta,mid-delta]),cosd([mid+delta,mid-delta]));
    [~,idx]=min(abs(candidates),[],2);
    selected=candidates(sub2ind([6 2],(1:6).',idx));
    U=U0.*cosd(selected)+V0.*sind(selected);
    V=cross(axisVec,U,2);
    V(V(:,3)<0,:)=-V(V(:,3)<0,:);
    branch=-sign(dot(D,V,2));
    m=struct('reference',reference,'centers',C,'U',U,'V',V, ...
        'upperOffsets',upperOffsets,'lengths',lengths,'branch',branch, ...
        'neutralRotation',rotation([0 -0.4683 0]));
end

function [angle,upper,lower,ok]=solveModel(m,p)
    R=rotation(p(4:6));
    upper=m.upperOffsets*R.'+m.reference+p(1:3);
    D=upper-m.centers;
    a=dot(D,m.U,2); b=dot(D,m.V,2);
    rhs=(dot(D,D,2)+dot(m.U,m.U,2)-m.lengths.^2)/2;
    amp=hypot(a,b);
    ok=all(amp>1e-4 & abs(rhs)<0.995*amp);
    if ~ok, angle=nan(6,1); lower=nan(6,3); return; end
    angle=atan2d(b,a)+m.branch.*acosd(max(-1,min(1,rhs./amp)));
    angle=atan2d(sind(angle),cosd(angle));
    lower=m.centers+m.U.*cosd(angle)+m.V.*sind(angle);
end

function R=rotation(p)
    c=cosd(p); s=sind(p);
    Rx=[1 0 0;0 c(1) -s(1);0 s(1) c(1)];
    Ry=[c(2) 0 s(2);0 1 0;-s(2) 0 c(2)];
    Rz=[c(3) -s(3) 0;s(3) c(3) 0;0 0 1];
    R=Rz*Ry*Rx;
end

function obj=platePatch(ax,top,bottom,color)
    % Mixed six-sided caps and four-sided walls, padded with NaN.
    sides=nan(6,6);
    for i=1:6
        j=mod(i,6)+1;
        sides(i,1:4)=[i j j+6 i+6];
    end
    faces=[1:6; (12:-1:7); sides];
    obj=patch(ax,'Vertices',[top;bottom],'Faces',faces,'FaceColor',color, ...
        'FaceAlpha',.90,'EdgeColor',max(0,color*.65),'LineWidth',.9);
end
