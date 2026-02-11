classdef ControlTunerApp < handle
% ControlTunerApp - Interactive PID Control Loop Tuner (SISO)
% Converted from web-based Control Tuner App by arnoutzw
% Requires MATLAB R2020b+ (no toolboxes needed)
%
% Usage: app = ControlTunerApp();

    properties (Access = private)
        % Main UI
        Fig
        ModeTabGroup

        % === SISO UI ===
        SISO_Tab
        SISO_SidebarTabs
        % Simulation
        SISO_Tend;  SISO_Ts  % Sample time (s)
        % Time Simulator
        SISO_LoopMode;  SISO_SigType;  SISO_SigAmp
        SISO_SigFreq;   SISO_SigDelay;  SISO_SigDuty
        SISO_X0;        SISO_SigAmpLabel
        SISO_SigFreqRow; SISO_SigDelayRow; SISO_SigDutyRow
        SISO_LblSigType
        % Plant
        SISO_PlantModel; SISO_PlantOrd
        SISO_K;  SISO_Tau; SISO_Wn; SISO_Zeta
        SISO_Mass; SISO_Cdamp; SISO_SpK
        SISO_R; SISO_L; SISO_Cap
        % Plant visibility handles
        SISO_RowOrd; SISO_RowK; SISO_RowTau; SISO_RowWn; SISO_RowZeta
        SISO_RowM; SISO_RowDamp; SISO_RowSpK
        SISO_RowR; SISO_RowL; SISO_RowCap
        % PID
        SISO_PIDOn; SISO_Kp; SISO_fi; SISO_fd; SISO_Tf
        % Filters (5x)
        SISO_FiltOn;  SISO_FiltType; SISO_FiltP1; SISO_FiltP2
        SISO_FiltL1;  SISO_FiltL2
        % Plot tabs & Axes
        SISO_PlotTabs
        SISO_MagAx; SISO_PhaseAx; SISO_ZoomFitBtn
        SISO_MSD_Ax; SISO_TimePlotAx
        SISO_MetricsLabel
        % MSD graphics
        MSD_WallObj; MSD_MassObj; MSD_SpringObj
        MSD_DampHouseObj; MSD_DampRodObj; MSD_ForceObj
        MSD_MassText
        % Animation
        AnimTimer; AnimData; AnimStartTic; AnimSpeed; AnimPaused
        MSD_Scale; MSD_TimeMarker
        % Anim controls
        SISO_PlayBtn; SISO_SpeedDrop; SISO_TimeLabel

        % === MIMO UI ===
        MIMO_Tab; MIMO_SidebarTabs
        % Simulation
        MIMO_Tend; MIMO_Ts  % Sample time (s)
        % Signals (3 channels: cell arrays)
        MIMO_SigType; MIMO_SigAmp; MIMO_SigFreq; MIMO_SigDelay
        MIMO_SigDuty; MIMO_X0
        MIMO_SigFreqRow; MIMO_SigDelayRow; MIMO_SigDutyRow
        % Plant parameters (3 channels: arrays)
        MIMO_Mass; MIMO_Cdamp; MIMO_SpK
        % PID (3 channels: cell arrays)
        MIMO_PIDOn; MIMO_Kp; MIMO_fi; MIMO_fd; MIMO_Tf
        % Plot tabs & axes
        MIMO_PlotTabs; MIMO_BodeMagAx; MIMO_BodePhaseAx; MIMO_ZoomFitBtn
        MIMO_Disc3DAx; MIMO_TimeAx; MIMO_MetricsLabel
        % 3D graphics handles
        MIMO_DiscObj; MIMO_SpringObjs; MIMO_BaseObj; MIMO_CoordAxes; MIMO_PosText
        % Animation data (3 channels)
        MIMO_AnimData
        % Animation controls
        MIMO_PlayBtn; MIMO_SpeedDrop; MIMO_TimeLabel
        MIMO_MagnificationField  % Magnification factor for visualization
        % Reference tracking
        MIMO_PathType; MIMO_PathAngle; MIMO_PathFreq; MIMO_PathDuration
        MIMO_SpiralZRate; MIMO_SpiralZRateLabel  % Z rise rate for Spiral Up (m/s)
        MIMO_ExecutePathBtn; MIMO_PathDesc; MIMO_RefTrackAx
        MIMO_RefPath  % Stores reference trajectory data
        % Data playback
        MIMO_LoadDataBtn; MIMO_PlayDataBtn; MIMO_PlaybackPreviewAx
        MIMO_RxInfoLabel; MIMO_RyInfoLabel; MIMO_ZInfoLabel; MIMO_DurationLabel
        MIMO_PlaybackInstr
        MIMO_LoadedTimeseries  % Stores loaded timeseries data {ts_rx, ts_ry, ts_z}

        % Colors
        DOF_Colors
        CLR_Amber; CLR_Blue; CLR_Green; CLR_Red; CLR_Gray
        CLR_BG0; CLR_BG1; CLR_BG2; CLR_Grid
        % Theme
        DarkMode
        ThemeSwitch
    end

    properties (Constant)
        FILT_TYPES    = {'Low-Pass','High-Pass','Band-Pass','Notch','Lead-Lag'}
        FILT_TYPE_IDS = {'lowpass','highpass','bandpass','notch','leadlag'}
        FILT_P1_LABELS = {'\omega_c','\omega_c','\omega_0','\omega_n','\omega_z'}
        FILT_P2_LABELS = {'\zeta','\zeta','\zeta','\zeta','\omega_p'}
        FILT_P1_DEFS = [10, 10, 10, 10, 10]
        FILT_P2_DEFS = [0.707, 0.707, 0.5, 0.1, 100]
    end

    methods (Access = public)
        function app = ControlTunerApp()
            % Colors
            app.DarkMode = false;
            app.setThemeColors();
            app.DOF_Colors = {[0.961 0.620 0.043],[0.231 0.510 0.965],...
                [0.133 0.773 0.369],[0.937 0.267 0.267],...
                [0.659 0.333 0.953],[0.925 0.282 0.600],...
                [0.078 0.722 0.651],[0.976 0.451 0.086]};

            app.SISO_FiltOn   = cell(1,5);
            app.SISO_FiltType = cell(1,5);
            app.SISO_FiltP1   = cell(1,5);
            app.SISO_FiltP2   = cell(1,5);
            app.SISO_FiltL1   = cell(1,5);
            app.SISO_FiltL2   = cell(1,5);

            % MIMO initialization (3 channels: Z, Rx, Ry)
            app.MIMO_PIDOn = cell(1,3);
            app.MIMO_Kp = cell(1,3);
            app.MIMO_fi = cell(1,3);
            app.MIMO_fd = cell(1,3);
            app.MIMO_Tf = cell(1,3);
            app.MIMO_SigType = cell(1,3);
            app.MIMO_SigAmp = cell(1,3);
            app.MIMO_SigFreq = cell(1,3);
            app.MIMO_SigDelay = cell(1,3);
            app.MIMO_SigDuty = cell(1,3);
            % Default plant params: [Z, Rx, Ry]
            app.MIMO_Mass = [1, 0.08, 0.05];      % kg, kg·m², kg·m²
            app.MIMO_Cdamp = [1, 0.2, 0.2];       % Ns/m, N·m·s/rad, N·m·s/rad
            app.MIMO_SpK = [10, 2, 2];            % N/m, N·m/rad, N·m/rad

            app.AnimSpeed = 1; app.AnimPaused = false;

            app.createUI();
            app.onPlantModelChanged();
            app.onSISOSignalChanged();
            app.updateSISO();
        end

        function delete(app)
            if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                stop(app.AnimTimer); delete(app.AnimTimer);
            end
            if isvalid(app.Fig), delete(app.Fig); end
        end
    end

    %% THEME 
    methods (Access = private)
        function setThemeColors(app)
            app.CLR_Amber = [0.961 0.620 0.043];
            app.CLR_Blue  = [0.231 0.510 0.965];
            app.CLR_Green = [0.133 0.773 0.369];
            app.CLR_Red   = [0.937 0.267 0.267];
            if app.DarkMode
                app.CLR_Gray = [0.631 0.631 0.667];
                app.CLR_BG0  = [0.055 0.055 0.065];
                app.CLR_BG1  = [0.094 0.094 0.106];
                app.CLR_BG2  = [0.153 0.153 0.165];
                app.CLR_Grid = [0.20  0.20  0.22 ];
            else
                app.CLR_Gray = [0.30 0.30 0.35];
                app.CLR_BG0  = [0.94 0.94 0.95];
                app.CLR_BG1  = [1.00 1.00 1.00];
                app.CLR_BG2  = [0.88 0.88 0.90];
                app.CLR_Grid = [0.78 0.78 0.80];
            end
        end

        function onThemeToggled(app)
            % Save old BG values before switching
            oldBG0 = app.CLR_BG0; oldBG1 = app.CLR_BG1; oldBG2 = app.CLR_BG2;
            oldGray = app.CLR_Gray;
            app.DarkMode = ~app.DarkMode;
            if app.DarkMode
                app.ThemeSwitch.Text = 'L';
            else
                app.ThemeSwitch.Text = 'D';
            end
            app.setThemeColors();
            app.applyTheme(oldBG0, oldBG1, oldBG2, oldGray);
            % Re-plot to pick up new colors
            app.updateSISO();
        end

        function applyTheme(app, oldBG0, oldBG1, oldBG2, oldGray)
            % Figure
            app.Fig.Color = app.CLR_BG0;

            % Tab backgrounds
            app.SISO_Tab.BackgroundColor = app.CLR_BG0;
            app.MIMO_Tab.BackgroundColor = app.CLR_BG0;

            % Re-style all axes
            allAxes = {app.SISO_MagAx, app.SISO_PhaseAx, app.SISO_TimePlotAx, ...
                       app.MIMO_BodeMagAx, app.MIMO_BodePhaseAx, app.MIMO_Disc3DAx, ...
                       app.MIMO_TimeAx, app.MIMO_RefTrackAx, app.MIMO_PlaybackPreviewAx};
            axColor = iif(app.DarkMode, [0.4 0.4 0.42], [0.45 0.45 0.50]);
            for i = 1:length(allAxes)
                ax = allAxes{i};
                if ~isempty(ax) && isvalid(ax)
                    ax.Color = app.CLR_BG1;
                    ax.XColor = axColor;
                    ax.YColor = axColor;
                    ax.GridColor = app.CLR_Grid;
                    ax.XLabel.Color = app.CLR_Gray;
                    ax.YLabel.Color = app.CLR_Gray;
                    if ~isempty(ax.Title)
                        ax.Title.Color = app.CLR_Gray;
                    end
                end
            end
            % MSD axes
            if ~isempty(app.SISO_MSD_Ax) && isvalid(app.SISO_MSD_Ax)
                app.SISO_MSD_Ax.Color = app.CLR_BG1;
            end

            % Recursively update panels, labels, tabs, etc.
            colorMap = struct('oldBG0',oldBG0,'oldBG1',oldBG1,'oldBG2',oldBG2,'oldGray',oldGray);
            app.applyThemeToChildren(app.Fig, colorMap);
        end

        function applyThemeToChildren(app, parent, cm)
            children = parent.Children;
            tol = 0.03;
            matchC = @(a, b) max(abs(a - b)) < tol;
            % Section labels: dark=[0.5 0.5 0.55], light=[0.45 0.45 0.50]
            % secOld = what they had before, secNew = what they should be now
            secOld = iif(app.DarkMode, [0.45 0.45 0.50], [0.5 0.5 0.55]);
            secNew = iif(app.DarkMode, [0.5 0.5 0.55], [0.45 0.45 0.50]);
            for i = 1:length(children)
                c = children(i);
                type = class(c);
                switch type
                    case 'matlab.ui.container.Panel'
                        bg = c.BackgroundColor;
                        if matchC(bg, cm.oldBG0)
                            c.BackgroundColor = app.CLR_BG0;
                        elseif matchC(bg, cm.oldBG1)
                            c.BackgroundColor = app.CLR_BG1;
                        elseif matchC(bg, cm.oldBG2)
                            c.BackgroundColor = app.CLR_BG2;
                        end
                        if isprop(c, 'ForegroundColor')
                            c.ForegroundColor = app.CLR_Gray;
                        end
                        app.applyThemeToChildren(c, cm);

                    case 'matlab.ui.container.Tab'
                        bg = c.BackgroundColor;
                        if matchC(bg, cm.oldBG0)
                            c.BackgroundColor = app.CLR_BG0;
                        elseif matchC(bg, cm.oldBG1)
                            c.BackgroundColor = app.CLR_BG1;
                        end
                        app.applyThemeToChildren(c, cm);

                    case 'matlab.ui.container.TabGroup'
                        app.applyThemeToChildren(c, cm);

                    case 'matlab.ui.container.GridLayout'
                        app.applyThemeToChildren(c, cm);

                    case 'matlab.ui.control.Label'
                        fc = c.FontColor;
                        if matchC(fc, cm.oldGray)
                            c.FontColor = app.CLR_Gray;
                        elseif matchC(fc, secOld)
                            c.FontColor = secNew;
                        end

                    case 'matlab.ui.control.CheckBox'
                        if matchC(c.FontColor, cm.oldGray)
                            c.FontColor = app.CLR_Gray;
                        end
                end
            end
        end
    end

    %% UI CREATION 
    methods (Access = private)
        function createUI(app)
            app.Fig = uifigure('Name','Control Loop Tuner',...
                'Position',[60 60 1340 780],'Color',app.CLR_BG0,...
                'CloseRequestFcn',@(~,~) delete(app));

            gl = uigridlayout(app.Fig,[2 1],'RowHeight',{24,'1x'},...
                'Padding',0,'RowSpacing',0);

            % Top bar with theme toggle
            topBar = uigridlayout(gl,[1 3],'ColumnWidth',{'1x',50,24},...
                'Padding',[6 2 6 2],'ColumnSpacing',4);
            topBar.Layout.Row = 1;
            uilabel(topBar); % spacer
            lbl = uilabel(topBar,'Text','Theme','FontColor',app.CLR_Gray,...
                'FontSize',10,'HorizontalAlignment','right');
            app.ThemeSwitch = uibutton(topBar,'Text','L',...
                'FontSize',11,'FontWeight','bold',...
                'ButtonPushedFcn',@(~,~) app.onThemeToggled());

            app.ModeTabGroup = uitabgroup(gl);
            app.ModeTabGroup.Layout.Row = 2;
            app.ModeTabGroup.SelectionChangedFcn = @(~,~) app.onModeTabChanged();

            app.SISO_Tab = uitab(app.ModeTabGroup,'Title','SISO',...
                'BackgroundColor',app.CLR_BG0);
            app.MIMO_Tab = uitab(app.ModeTabGroup,'Title','MIMO (3-DoF)',...
                'BackgroundColor',app.CLR_BG0);

            app.createSISOUI();
            app.createMIMOUI();
        end

        %% ---------- SISO UI ----------
        function createSISOUI(app)
            gl = uigridlayout(app.SISO_Tab,[1 2],'ColumnWidth',{290,'1x'},...
                'Padding',2,'ColumnSpacing',4);

            % --- Sidebar ---
            sidePanel = uipanel(gl,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            sideGL = uigridlayout(sidePanel,[1 1],'Padding',2);
            app.SISO_SidebarTabs = uitabgroup(sideGL);

            % Tab: Simulation
            simTab = uitab(app.SISO_SidebarTabs,'Title','Sim','BackgroundColor',app.CLR_BG1);
            sg = uigridlayout(simTab,[20 2],'ColumnWidth',{90,'1x'},...
                'RowHeight',repmat({25},1,20),'Padding',[6 6 6 6],'RowSpacing',3);
            app.addSectionLabel(sg, 1, 'SIMULATION SETTINGS');
            app.SISO_Tend = app.addNumField(sg, 2, 'T_end (s)', 10);
            app.SISO_Ts = app.addNumField(sg, 3, 'Sample Time (s)', 0.00025);
            app.addSectionLabel(sg, 5, 'TIME SIMULATOR');
            app.SISO_LoopMode = app.addDropdown(sg, 7, 'Mode', {'Open Loop','Closed Loop'}, 'Open Loop');
            app.SISO_LblSigType = uilabel(sg,'Text','Force','FontColor',app.CLR_Gray,'FontSize',11);
            app.SISO_LblSigType.Layout.Row = 7; app.SISO_LblSigType.Layout.Column = 1;
            app.SISO_SigType = uidropdown(sg,'Items',{'Step','Ramp','Sine','Square','Sawtooth'},...
                'Value','Step','FontSize',11,'ValueChangedFcn',@(~,~) app.onSISOSignalChanged());
            app.SISO_SigType.Layout.Row = 7; app.SISO_SigType.Layout.Column = 2;
            app.SISO_SigAmpLabel = uilabel(sg,'Text','Amplitude','FontColor',app.CLR_Gray,'FontSize',11);
            app.SISO_SigAmpLabel.Layout.Row = 8; app.SISO_SigAmpLabel.Layout.Column = 1;
            app.SISO_SigAmp = app.addNumFieldRaw(sg, 8, 1);
            [app.SISO_SigFreqRow, app.SISO_SigFreq] = app.addToggleRow(sg, 9, 'Freq (Hz)', 1);
            [app.SISO_SigDelayRow, app.SISO_SigDelay] = app.addToggleRow(sg, 10, 'Delay (s)', 0);
            [app.SISO_SigDutyRow, app.SISO_SigDuty] = app.addToggleRow(sg, 11, 'Duty (%)', 50);
            lx0 = uilabel(sg,'Text','x_0','FontColor',app.CLR_Gray,'FontSize',11);
            lx0.Layout.Row=12; lx0.Layout.Column=1;
            app.SISO_X0 = uieditfield(sg,'text','Value','0','FontSize',11);
            app.SISO_X0.Layout.Row=12; app.SISO_X0.Layout.Column=2;
            app.SISO_X0.ValueChangedFcn = @(~,~) app.updateSISO();

            % Tab: Plant + PID
            pTab = uitab(app.SISO_SidebarTabs,'Title','Plant/PID','BackgroundColor',app.CLR_BG1);
            pg = uigridlayout(pTab,[22 2],'ColumnWidth',{90,'1x'},...
                'RowHeight',repmat({25},1,22),'Padding',[6 6 6 6],'RowSpacing',3);
            app.addSectionLabel(pg, 1, 'PLANT MODEL G(s)');
            app.SISO_PlantModel = app.addDropdown(pg, 2, 'Model', ...
                {'Generic','Mass-Spring-Damper','RL Circuit','RLC Circuit'}, 'Mass-Spring-Damper');
            app.SISO_PlantModel.ValueChangedFcn = @(~,~) app.onPlantModelChanged();
            [app.SISO_RowOrd, app.SISO_PlantOrd] = app.addDDRow(pg, 3, 'Order', {'1st','2nd'}, '2nd');
            [app.SISO_RowK, app.SISO_K]       = app.addNFRow(pg, 4, 'K', 1);
            [app.SISO_RowTau, app.SISO_Tau]    = app.addNFRow(pg, 5, 'tau (s)', 1);
            [app.SISO_RowWn, app.SISO_Wn]      = app.addNFRow(pg, 6, 'wn (rad/s)', 1);
            [app.SISO_RowZeta, app.SISO_Zeta]  = app.addNFRow(pg, 7, 'zeta', 0.5);
            [app.SISO_RowM, app.SISO_Mass]     = app.addNFRow(pg, 8, 'm (kg)', 1);
            [app.SISO_RowDamp, app.SISO_Cdamp] = app.addNFRow(pg, 9, 'c (Ns/m)', 0.5);
            [app.SISO_RowSpK, app.SISO_SpK]    = app.addNFRow(pg, 10, 'k (N/m)', 1);
            [app.SISO_RowR, app.SISO_R]        = app.addNFRow(pg, 11, 'R (Ohm)', 100);
            [app.SISO_RowL, app.SISO_L]        = app.addNFRow(pg, 12, 'L (H)', 0.1);
            [app.SISO_RowCap, app.SISO_Cap]    = app.addNFRow(pg, 13, 'C (F)', 0.0001);

            app.addSectionLabel(pg, 15, 'PID CONTROLLER C(s)');
            app.SISO_PIDOn = uicheckbox(pg,'Text','Enabled','Value',false,...
                'FontColor',app.CLR_Gray,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.onPIDToggle());
            app.SISO_PIDOn.Layout.Row=16; app.SISO_PIDOn.Layout.Column=[1 2];
            app.SISO_Kp = app.addNumField(pg, 17, 'Kp', 1);
            app.SISO_fi = app.addNumField(pg, 18, 'fi (Hz)', 0.08);
            app.SISO_fd = app.addNumField(pg, 19, 'fd (Hz)', 0.8);
            app.SISO_Tf = app.addNumField(pg, 20, 'Tf (s)', 0.01);

            % Tab: Filters
            fTab = uitab(app.SISO_SidebarTabs,'Title','Filters','BackgroundColor',app.CLR_BG1);
            fg = uigridlayout(fTab,[17 4],'ColumnWidth',{20,82,55,'1x'},...
                'RowHeight',repmat({24},1,17),'Padding',[6 6 6 6],'RowSpacing',2);
            app.addSectionLabel2(fg, 1, 'FILTERS F(s)');
            for i = 1:5
                r = 1 + (i-1)*3 + 1;
                app.SISO_FiltOn{i} = uicheckbox(fg,'Text','','Value',false,...
                    'ValueChangedFcn',@(~,~) app.updateSISO());
                app.SISO_FiltOn{i}.Layout.Row=r; app.SISO_FiltOn{i}.Layout.Column=1;
                fl = uilabel(fg,'Text',sprintf('F%d',i),'FontColor',app.CLR_Gray,...
                    'FontSize',11,'FontWeight','bold');
                fl.Layout.Row=r; fl.Layout.Column=2;
                app.SISO_FiltType{i} = uidropdown(fg,'Items',app.FILT_TYPES,...
                    'Value',app.FILT_TYPES{1},'FontSize',10,...
                    'ValueChangedFcn',@(~,~) app.onFilterTypeChanged(i));
                app.SISO_FiltType{i}.Layout.Row=r; app.SISO_FiltType{i}.Layout.Column=[3 4];
                app.SISO_FiltL1{i} = uilabel(fg,'Text',app.FILT_P1_LABELS{1},...
                    'FontColor',app.CLR_Gray,'FontSize',10,'Interpreter','tex');
                app.SISO_FiltL1{i}.Layout.Row=r+1; app.SISO_FiltL1{i}.Layout.Column=[1 2];
                app.SISO_FiltP1{i} = uieditfield(fg,'numeric','Value',app.FILT_P1_DEFS(1),...
                    'FontSize',10,'ValueChangedFcn',@(~,~) app.updateSISO());
                app.SISO_FiltP1{i}.Layout.Row=r+1; app.SISO_FiltP1{i}.Layout.Column=[3 4];
                app.SISO_FiltL2{i} = uilabel(fg,'Text',app.FILT_P2_LABELS{1},...
                    'FontColor',app.CLR_Gray,'FontSize',10,'Interpreter','tex');
                app.SISO_FiltL2{i}.Layout.Row=r+2; app.SISO_FiltL2{i}.Layout.Column=[1 2];
                app.SISO_FiltP2{i} = uieditfield(fg,'numeric','Value',app.FILT_P2_DEFS(1),...
                    'FontSize',10,'ValueChangedFcn',@(~,~) app.updateSISO());
                app.SISO_FiltP2{i}.Layout.Row=r+2; app.SISO_FiltP2{i}.Layout.Column=[3 4];
            end

            % --- Plot Area ---
            plotPanel = uipanel(gl,'BackgroundColor',app.CLR_BG0,'BorderType','none');
            ppGL = uigridlayout(plotPanel,[3 1],'RowHeight',{22,22,'1x'},...
                'Padding',[4 4 4 4],'RowSpacing',4);

            app.SISO_MetricsLabel = uilabel(ppGL,'Text','',...
                'FontColor',app.CLR_Gray,'FontSize',11,...
                'FontName','Courier New','Interpreter','tex');
            app.SISO_MetricsLabel.Layout.Row = 1;

            app.SISO_PlotTabs = uitabgroup(ppGL);
            app.SISO_PlotTabs.Layout.Row = 3;
            app.SISO_PlotTabs.SelectionChangedFcn = @(~,~) app.onSISOPlotTabChanged();

            % Bode Tab
            bodeTab = uitab(app.SISO_PlotTabs,'Title','Bode Plot','BackgroundColor',app.CLR_BG0);
            bg = uigridlayout(bodeTab,[3 1],'Padding',2,'RowSpacing',2,'RowHeight',{28,'1x','1x'});

            % Zoom fit button panel
            btnPanel = uipanel(bg,'BackgroundColor',app.CLR_BG0,'BorderType','none');
            btnPanel.Layout.Row = 1;
            btnG = uigridlayout(btnPanel,[1 2],'ColumnWidth',{'1x',100},'Padding',[4 2 4 2]);
            app.SISO_ZoomFitBtn = uibutton(btnG,'Text','Zoom to Fit','FontSize',10,...
                'ButtonPushedFcn',@(~,~) app.zoomFitSISO());
            app.SISO_ZoomFitBtn.Layout.Column = 2;

            app.SISO_MagAx = uiaxes(bg);
            app.SISO_MagAx.Layout.Row = 2;
            app.SISO_PhaseAx = uiaxes(bg);
            app.SISO_PhaseAx.Layout.Row = 3;
            app.styleAxes(app.SISO_MagAx, 'Frequency (Hz)', 'Magnitude (dB)');
            app.styleAxes(app.SISO_PhaseAx, 'Frequency (Hz)', 'Phase (deg)');
            % Link x-axes so zooming/panning one affects both
            linkaxes([app.SISO_MagAx, app.SISO_PhaseAx], 'x');

            % Simulator Tab
            simTabPlot = uitab(app.SISO_PlotTabs,'Title','Simulator','BackgroundColor',app.CLR_BG0);
            simG = uigridlayout(simTabPlot,[2 2],'RowHeight',{'1x',30},...
                'ColumnWidth',{'2x','3x'},'Padding',2,'ColumnSpacing',4);
            app.SISO_MSD_Ax = uiaxes(simG);
            app.SISO_MSD_Ax.Layout.Row = 1; app.SISO_MSD_Ax.Layout.Column = 1;
            app.styleMSDAx(app.SISO_MSD_Ax);
            app.SISO_TimePlotAx = uiaxes(simG);
            app.SISO_TimePlotAx.Layout.Row = 1; app.SISO_TimePlotAx.Layout.Column = 2;
            app.styleAxes(app.SISO_TimePlotAx, 'Time (s)', 'Amplitude');
            % Animation controls
            ctrlG = uigridlayout(simG,[1 6],'ColumnWidth',{60,60,80,100,80,80},...
                'Padding',0,'ColumnSpacing',6);
            ctrlG.Layout.Row = 2; ctrlG.Layout.Column = [1 2];
            app.SISO_PlayBtn = uibutton(ctrlG,'Text','Play',...
                'ButtonPushedFcn',@(~,~) app.toggleAnim());
            uibutton(ctrlG,'Text','Restart','ButtonPushedFcn',@(~,~) app.restartAnim());
            app.SISO_SpeedDrop = uidropdown(ctrlG,'Items',{'0.25x','0.5x','1x','2x','4x'},...
                'Value','1x','ValueChangedFcn',@(~,~) app.onSpeedChanged());
            app.SISO_TimeLabel = uilabel(ctrlG,'Text','0.00s','FontColor',app.CLR_Gray,...
                'FontSize',11,'FontName','Courier New');
        end

        %% ---------- MIMO Helper Functions ----------
        function ef = addNumFieldMIMO(app, grid, row, label, val, ~)
            lbl = matlab.ui.control.Label('Parent', grid, 'Text', label, ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            ef = uieditfield(grid,'numeric','Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateMIMO());
            ef.Layout.Row = row; ef.Layout.Column = 2;
        end

        function dd = addDropdownMIMO(app, grid, row, label, items, val, ~)
            lbl = matlab.ui.control.Label('Parent', grid, 'Text', label, ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            dd = uidropdown(grid,'Items',items,'Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateMIMO());
            dd.Layout.Row = row; dd.Layout.Column = 2;
        end

        function [lbl, ef] = addToggleRowMIMO(app, grid, row, label, val, ~)
            lbl = matlab.ui.control.Label('Parent', grid, 'Text', label, ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            ef = uieditfield(grid,'numeric','Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateMIMO());
            ef.Layout.Row = row; ef.Layout.Column = 2;
        end

        %% ---------- MIMO UI ----------
        function createMIMOUI(app)
            gl = uigridlayout(app.MIMO_Tab,[1 2],'ColumnWidth',{320,'1x'},...
                'Padding',2,'ColumnSpacing',4);

            % --- Sidebar ---
            sidePanel = uipanel(gl,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            sideGL = uigridlayout(sidePanel,[1 1],'Padding',2);
            app.MIMO_SidebarTabs = uitabgroup(sideGL);

            % === Tab: Simulation ===
            simTab = uitab(app.MIMO_SidebarTabs,'Title','Sim','BackgroundColor',app.CLR_BG1);
            sg = uigridlayout(simTab,[25 2],'ColumnWidth',{100,'1x'},...
                'RowHeight',repmat({25},1,25),'Padding',[6 6 6 6],'RowSpacing',3);

            app.addSectionLabel(sg, 1, 'SIMULATION SETTINGS');

            % T_end
            lbl = matlab.ui.control.Label('Parent', sg, 'Text', 'T_end (s)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl.Layout.Row=2; lbl.Layout.Column=1;
            app.MIMO_Tend = uieditfield(sg,'numeric','Value',10,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateMIMO());
            app.MIMO_Tend.Layout.Row=2; app.MIMO_Tend.Layout.Column=2;

            % Sample time (Ts)
            lbl = matlab.ui.control.Label('Parent', sg, 'Text', 'Sample Time (s)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl.Layout.Row=3; lbl.Layout.Column=1;
            app.MIMO_Ts = uieditfield(sg,'numeric','Value',0.00025,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateMIMO(),...
                'Limits',[1e-6 1]);  % Reasonable limits: 1μs to 1s
            app.MIMO_Ts.Layout.Row=3; app.MIMO_Ts.Layout.Column=2;

            % Signal generators for 3 channels
            channelNames = {'Z (vert)', 'Rx (tilt)', 'Ry (tilt)'};
            for ch = 1:3
                rowBase = 4 + (ch-1)*6;  % Adjusted since we removed one row
                app.addSectionLabel(sg, rowBase, ['CHANNEL ' num2str(ch) ': ' channelNames{ch}]);

                app.MIMO_SigType{ch} = app.addDropdownMIMO(sg, rowBase+1, 'Type', ...
                    {'Step','Ramp','Sine','Square','Sawtooth','Reference'}, 'Step', ch);
                app.MIMO_SigAmp{ch} = app.addNumFieldMIMO(sg, rowBase+2, 'Amplitude', 1, ch);
                [app.MIMO_SigFreqRow{ch}, app.MIMO_SigFreq{ch}] = app.addToggleRowMIMO(sg, rowBase+3, 'Freq (Hz)', 1, ch);
                [app.MIMO_SigDelayRow{ch}, app.MIMO_SigDelay{ch}] = app.addToggleRowMIMO(sg, rowBase+4, 'Delay (s)', 0, ch);
                [app.MIMO_SigDutyRow{ch}, app.MIMO_SigDuty{ch}] = app.addToggleRowMIMO(sg, rowBase+5, 'Duty (%)', 50, ch);

                % Hide duty row initially (only show for Square wave)
                app.MIMO_SigDutyRow{ch}.Visible = 'off';

                % Add callback to show/hide duty based on signal type
                app.MIMO_SigType{ch}.ValueChangedFcn = @(src,~) app.onMIMOSignalTypeChanged(ch, src.Value);
            end

            % === Tab: Plant ===
            plantTab = uitab(app.MIMO_SidebarTabs,'Title','Plant','BackgroundColor',app.CLR_BG1);
            pg = uigridlayout(plantTab,[14 2],'ColumnWidth',{100,'1x'},...
                'RowHeight',repmat({25},1,14),'Padding',[6 6 6 6],'RowSpacing',3);

            app.addSectionLabel(pg, 1, 'PLANT PARAMETERS');

            % Z channel (vertical)
            app.addSectionLabel(pg, 3, 'Z-AXIS (Vertical)');
            lbl1 = matlab.ui.control.Label('Parent', pg, 'Text', 'Mass (kg)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl1.Layout.Row=4; lbl1.Layout.Column=1;
            ef1 = uieditfield(pg,'numeric','Value',app.MIMO_Mass(1),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(1,'Mass',src.Value));
            ef1.Layout.Row=4; ef1.Layout.Column=2;

            lbl2 = matlab.ui.control.Label('Parent', pg, 'Text', 'Damping (Ns/m)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl2.Layout.Row=5; lbl2.Layout.Column=1;
            ef2 = uieditfield(pg,'numeric','Value',app.MIMO_Cdamp(1),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(1,'Cdamp',src.Value));
            ef2.Layout.Row=5; ef2.Layout.Column=2;

            lbl3 = matlab.ui.control.Label('Parent', pg, 'Text', 'Spring (N/m)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl3.Layout.Row=6; lbl3.Layout.Column=1;
            ef3 = uieditfield(pg,'numeric','Value',app.MIMO_SpK(1),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(1,'SpK',src.Value));
            ef3.Layout.Row=6; ef3.Layout.Column=2;

            % Rx channel (tilt X)
            app.addSectionLabel(pg, 7, 'Rx-AXIS (Tilt X)');
            lbl4 = matlab.ui.control.Label('Parent', pg, 'Text', 'Inertia (kg·m²)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl4.Layout.Row=8; lbl4.Layout.Column=1;
            ef4 = uieditfield(pg,'numeric','Value',app.MIMO_Mass(2),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(2,'Mass',src.Value));
            ef4.Layout.Row=8; ef4.Layout.Column=2;

            lbl5 = matlab.ui.control.Label('Parent', pg, 'Text', 'Damping (N·m·s)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl5.Layout.Row=9; lbl5.Layout.Column=1;
            ef5 = uieditfield(pg,'numeric','Value',app.MIMO_Cdamp(2),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(2,'Cdamp',src.Value));
            ef5.Layout.Row=9; ef5.Layout.Column=2;

            lbl6 = matlab.ui.control.Label('Parent', pg, 'Text', 'Spring (N·m/rad)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl6.Layout.Row=10; lbl6.Layout.Column=1;
            ef6 = uieditfield(pg,'numeric','Value',app.MIMO_SpK(2),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(2,'SpK',src.Value));
            ef6.Layout.Row=10; ef6.Layout.Column=2;

            % Ry channel (tilt Y)
            app.addSectionLabel(pg, 11, 'Ry-AXIS (Tilt Y)');
            lbl7 = matlab.ui.control.Label('Parent', pg, 'Text', 'Inertia (kg·m²)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl7.Layout.Row=12; lbl7.Layout.Column=1;
            ef7 = uieditfield(pg,'numeric','Value',app.MIMO_Mass(3),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(3,'Mass',src.Value));
            ef7.Layout.Row=12; ef7.Layout.Column=2;

            lbl8 = matlab.ui.control.Label('Parent', pg, 'Text', 'Damping (N·m·s)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl8.Layout.Row=13; lbl8.Layout.Column=1;
            ef8 = uieditfield(pg,'numeric','Value',app.MIMO_Cdamp(3),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(3,'Cdamp',src.Value));
            ef8.Layout.Row=13; ef8.Layout.Column=2;

            lbl9 = matlab.ui.control.Label('Parent', pg, 'Text', 'Spring (N·m/rad)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl9.Layout.Row=14; lbl9.Layout.Column=1;
            ef9 = uieditfield(pg,'numeric','Value',app.MIMO_SpK(3),'FontSize',11,...
                'ValueChangedFcn',@(src,~) app.onMIMOPlantChanged(3,'SpK',src.Value));
            ef9.Layout.Row=14; ef9.Layout.Column=2;

            % === Tab: PID ===
            pidTab = uitab(app.MIMO_SidebarTabs,'Title','PID','BackgroundColor',app.CLR_BG1);
            pidG = uigridlayout(pidTab,[17 2],'ColumnWidth',{100,'1x'},...
                'RowHeight',repmat({25},1,17),'Padding',[6 6 6 6],'RowSpacing',2);

            app.addSectionLabel(pidG, 1, 'PID CONTROLLERS');

            % 3 PID controllers
            for ch = 1:3
                rowBase = 1 + (ch-1)*5;
                col = app.DOF_Colors{ch};

                lbl = matlab.ui.control.Label('Parent', pidG, 'Text', ['Ch' num2str(ch) ' ' channelNames{ch}], ...
                    'FontColor', col, 'FontWeight', 'bold', 'FontSize', 11);
                lbl.Layout.Row = rowBase+1; lbl.Layout.Column = 1;

                app.MIMO_PIDOn{ch} = uicheckbox(pidG,'Text','Enabled','Value',false,...
                    'FontColor',app.CLR_Gray,'FontSize',10,...
                    'ValueChangedFcn',@(~,~) app.updateMIMO());
                app.MIMO_PIDOn{ch}.Layout.Row = rowBase+1;
                app.MIMO_PIDOn{ch}.Layout.Column = 2;

                app.MIMO_Kp{ch} = app.addNumFieldMIMO(pidG, rowBase+2, 'Kp', 10, ch);
                app.MIMO_fi{ch} = app.addNumFieldMIMO(pidG, rowBase+3, 'fi (Hz)', 0.08, ch);
                app.MIMO_fd{ch} = app.addNumFieldMIMO(pidG, rowBase+4, 'fd (Hz)', 0.8, ch);
                app.MIMO_Tf{ch} = app.addNumFieldMIMO(pidG, rowBase+5, 'Tf (s)', 0.01, ch);
            end

            % --- Plot Area ---
            plotPanel = uipanel(gl,'BackgroundColor',app.CLR_BG0,'BorderType','none');
            ppGL = uigridlayout(plotPanel,[3 1],'RowHeight',{22,22,'1x'},...
                'Padding',[4 4 4 4],'RowSpacing',4);

            app.MIMO_MetricsLabel = matlab.ui.control.Label('Parent', ppGL, 'Text', '', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, ...
                'FontName', 'Courier New', 'Interpreter', 'tex');
            app.MIMO_MetricsLabel.Layout.Row = 1;

            % Animation controls
            ctrlG = uigridlayout(ppGL,[1 6],'ColumnWidth',{60,60,80,100,80,80},...
                'Padding',0,'ColumnSpacing',6);
            ctrlG.Layout.Row = 2;
            app.MIMO_PlayBtn = uibutton(ctrlG,'Text','Play',...
                'ButtonPushedFcn',@(~,~) app.toggleMIMOAnim());
            uibutton(ctrlG,'Text','Restart','ButtonPushedFcn',@(~,~) app.restartMIMOAnim());
            app.MIMO_SpeedDrop = uidropdown(ctrlG,'Items',{'0.25x','0.5x','1x','2x','4x'},...
                'Value','1x','ValueChangedFcn',@(~,~) app.onSpeedChanged());
            app.MIMO_TimeLabel = matlab.ui.control.Label('Parent', ctrlG, 'Text', '0.00s', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'FontName', 'Courier New');

            % Magnification control
            magLabel = matlab.ui.control.Label('Parent', ctrlG, 'Text', 'Mag:', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'HorizontalAlignment', 'right');
            app.MIMO_MagnificationField = uieditfield(ctrlG, 'numeric', 'Value', 1.0, ...
                'FontSize', 11, 'Limits', [0.1 100], 'ValueDisplayFormat', '%.1f×');

            app.MIMO_PlotTabs = uitabgroup(ppGL);
            app.MIMO_PlotTabs.Layout.Row = 3;
            app.MIMO_PlotTabs.SelectionChangedFcn = @(~,~) app.updateMIMO();

            % Bode Tab
            bodeTab = uitab(app.MIMO_PlotTabs,'Title','Bode Plot','BackgroundColor',app.CLR_BG0);
            bg = uigridlayout(bodeTab,[3 1],'Padding',2,'RowSpacing',2,'RowHeight',{28,'1x','1x'});

            % Zoom fit button panel
            btnPanel = uipanel(bg,'BackgroundColor',app.CLR_BG0,'BorderType','none');
            btnPanel.Layout.Row = 1;
            btnG = uigridlayout(btnPanel,[1 2],'ColumnWidth',{'1x',100},'Padding',[4 2 4 2]);
            app.MIMO_ZoomFitBtn = uibutton(btnG,'Text','Zoom to Fit','FontSize',10,...
                'ButtonPushedFcn',@(~,~) app.zoomFitMIMO());
            app.MIMO_ZoomFitBtn.Layout.Column = 2;

            app.MIMO_BodeMagAx = uiaxes(bg);
            app.MIMO_BodeMagAx.Layout.Row = 2;
            app.MIMO_BodePhaseAx = uiaxes(bg);
            app.MIMO_BodePhaseAx.Layout.Row = 3;
            app.styleAxes(app.MIMO_BodeMagAx, 'Frequency (Hz)', 'Magnitude (dB)');
            app.styleAxes(app.MIMO_BodePhaseAx, 'Frequency (Hz)', 'Phase (deg)');
            % Link x-axes so zooming/panning one affects both
            linkaxes([app.MIMO_BodeMagAx, app.MIMO_BodePhaseAx], 'x');

            % 3D View Tab
            disc3DTab = uitab(app.MIMO_PlotTabs,'Title','3D View','BackgroundColor',app.CLR_BG0);
            d3g = uigridlayout(disc3DTab,[1 1],'Padding',2);
            app.MIMO_Disc3DAx = uiaxes(d3g);
            app.MIMO_Disc3DAx.Color = app.CLR_BG1;

            % Time Plots Tab
            timeTab = uitab(app.MIMO_PlotTabs,'Title','Time Plots','BackgroundColor',app.CLR_BG0);
            tg = uigridlayout(timeTab,[1 1],'Padding',2);
            app.MIMO_TimeAx = uiaxes(tg);
            app.styleAxes(app.MIMO_TimeAx, 'Time (s)', 'Amplitude');

            % Reference Tracking Tab
            refTab = uitab(app.MIMO_PlotTabs,'Title','Reference Tracking','BackgroundColor',app.CLR_BG0);
            rg = uigridlayout(refTab,[1 2],'ColumnWidth',{250,'1x'},'Padding',2,'ColumnSpacing',4);

            % Left panel: Path controls
            refPanel = uipanel(rg,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            refG = uigridlayout(refPanel,[10 2],'ColumnWidth',{100,'1x'},...
                'RowHeight',repmat({28},1,10),'Padding',[10 10 10 10],'RowSpacing',4);

            pathTitleLbl = matlab.ui.control.Label('Parent', refG, 'Text', 'PATH TRACKING', ...
                'FontColor', [0.5 0.5 0.55], 'FontSize', 10, 'FontWeight', 'bold');
            pathTitleLbl.Layout.Row=1;
            pathTitleLbl.Layout.Column=[1 2];

            lbl = matlab.ui.control.Label('Parent', refG, 'Text', 'Path Type', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl.Layout.Row=2; lbl.Layout.Column=1;
            app.MIMO_PathType = uidropdown(refG,'Items',...
                {'Circular Tilt','Figure-8','Spiral Up','Cone Trace'},...
                'Value','Circular Tilt','FontSize',11);
            app.MIMO_PathType.Layout.Row=2; app.MIMO_PathType.Layout.Column=2;

            lbl2 = matlab.ui.control.Label('Parent', refG, 'Text', 'Tilt Angle (°)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl2.Layout.Row=3; lbl2.Layout.Column=1;
            app.MIMO_PathAngle = uieditfield(refG,'numeric','Value',25,'FontSize',11);
            app.MIMO_PathAngle.Layout.Row=3; app.MIMO_PathAngle.Layout.Column=2;

            lbl3 = matlab.ui.control.Label('Parent', refG, 'Text', 'Frequency (Hz)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl3.Layout.Row=4; lbl3.Layout.Column=1;
            app.MIMO_PathFreq = uieditfield(refG,'numeric','Value',0.3,'FontSize',11);
            app.MIMO_PathFreq.Layout.Row=4; app.MIMO_PathFreq.Layout.Column=2;

            lbl4 = matlab.ui.control.Label('Parent', refG, 'Text', 'Duration (s)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11);
            lbl4.Layout.Row=5; lbl4.Layout.Column=1;
            app.MIMO_PathDuration = uieditfield(refG,'numeric','Value',10,'FontSize',11);
            app.MIMO_PathDuration.Layout.Row=5; app.MIMO_PathDuration.Layout.Column=2;

            app.MIMO_SpiralZRateLabel = matlab.ui.control.Label('Parent', refG, 'Text', 'Z Rate (m/s)', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'Visible', 'off');
            app.MIMO_SpiralZRateLabel.Layout.Row=6; app.MIMO_SpiralZRateLabel.Layout.Column=1;
            app.MIMO_SpiralZRate = uieditfield(refG,'numeric','Value',0.05,'FontSize',11, 'Visible', 'off', ...
                'ValueChangedFcn', @(~,~) app.updateMIMOPathDescription());
            app.MIMO_SpiralZRate.Layout.Row=6; app.MIMO_SpiralZRate.Layout.Column=2;

            app.MIMO_ExecutePathBtn = uibutton(refG,'Text','Execute Path',...
                'FontSize',12,'FontWeight','bold',...
                'ButtonPushedFcn',@(~,~) app.executeMIMOPath());
            app.MIMO_ExecutePathBtn.Layout.Row=7; app.MIMO_ExecutePathBtn.Layout.Column=[1 2];

            % Description
            app.MIMO_PathDesc = matlab.ui.control.Label('Parent', refG, 'Text', '', ...
                'FontColor', app.CLR_Gray, 'FontSize', 10, 'WordWrap', 'on');
            app.MIMO_PathDesc.Layout.Row=[8 10]; app.MIMO_PathDesc.Layout.Column=[1 2];
            app.updateMIMOPathDescription();
            app.MIMO_PathType.ValueChangedFcn = @(~,~) app.updateMIMOPathDescription();

            % Right panel: 3D visualization
            refAxPanel = uipanel(rg,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            refAxG = uigridlayout(refAxPanel,[1 1],'Padding',2);
            app.MIMO_RefTrackAx = uiaxes(refAxG);
            app.MIMO_RefTrackAx.Color = app.CLR_BG1;
            title(app.MIMO_RefTrackAx,'Reference Path Preview','Color',app.CLR_Gray);

            % Playback Tab - for loading and playing timeseries data
            playbackTab = uitab(app.MIMO_PlotTabs,'Title','Data Playback','BackgroundColor',app.CLR_BG0);
            pbg = uigridlayout(playbackTab,[1 2],'ColumnWidth',{300,'1x'},'Padding',2,'ColumnSpacing',4);

            % Left panel: Controls
            pbCtrlPanel = uipanel(pbg,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            pbCtrlG = uigridlayout(pbCtrlPanel,[12 2],'ColumnWidth',{120,'1x'},...
                'RowHeight',{30 30 30 30 30 30 30 30 30 30 30 '1x'},'Padding',[10 10 10 10],'RowSpacing',6);

            % Title
            titleLbl = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'TIMESERIES PLAYBACK', ...
                'FontColor', [0.5 0.5 0.55], 'FontSize', 10, 'FontWeight', 'bold');
            titleLbl.Layout.Row = 1; titleLbl.Layout.Column = [1 2];

            % Load button
            app.MIMO_LoadDataBtn = uibutton(pbCtrlG, 'Text', 'Load Workspace Data...', ...
                'FontSize', 11, 'ButtonPushedFcn', @(~,~) app.loadMIMOTimeseries());
            app.MIMO_LoadDataBtn.Layout.Row = 2; app.MIMO_LoadDataBtn.Layout.Column = [1 2];

            % Data info labels
            lbl1 = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Rx Timeseries:', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'FontWeight', 'bold');
            lbl1.Layout.Row = 3; lbl1.Layout.Column = 1;
            app.MIMO_RxInfoLabel = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Not loaded', ...
                'FontColor', [0.6 0.6 0.6], 'FontSize', 10);
            app.MIMO_RxInfoLabel.Layout.Row = 3; app.MIMO_RxInfoLabel.Layout.Column = 2;

            lbl2 = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Ry Timeseries:', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'FontWeight', 'bold');
            lbl2.Layout.Row = 4; lbl2.Layout.Column = 1;
            app.MIMO_RyInfoLabel = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Not loaded', ...
                'FontColor', [0.6 0.6 0.6], 'FontSize', 10);
            app.MIMO_RyInfoLabel.Layout.Row = 4; app.MIMO_RyInfoLabel.Layout.Column = 2;

            lbl3 = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Z Timeseries:', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'FontWeight', 'bold');
            lbl3.Layout.Row = 5; lbl3.Layout.Column = 1;
            app.MIMO_ZInfoLabel = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Not loaded', ...
                'FontColor', [0.6 0.6 0.6], 'FontSize', 10);
            app.MIMO_ZInfoLabel.Layout.Row = 5; app.MIMO_ZInfoLabel.Layout.Column = 2;

            % Duration info
            lbl4 = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', 'Duration:', ...
                'FontColor', app.CLR_Gray, 'FontSize', 11, 'FontWeight', 'bold');
            lbl4.Layout.Row = 6; lbl4.Layout.Column = 1;
            app.MIMO_DurationLabel = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', '—', ...
                'FontColor', [0.6 0.6 0.6], 'FontSize', 10);
            app.MIMO_DurationLabel.Layout.Row = 6; app.MIMO_DurationLabel.Layout.Column = 2;

            % Play button
            app.MIMO_PlayDataBtn = uibutton(pbCtrlG, 'Text', 'Play Loaded Data', ...
                'FontSize', 11, 'Enable', 'off', ...
                'ButtonPushedFcn', @(~,~) app.playMIMOTimeseries());
            app.MIMO_PlayDataBtn.Layout.Row = 8; app.MIMO_PlayDataBtn.Layout.Column = [1 2];

            % Instructions
            instrText = sprintf(['Load timeseries data from workspace:\n\n' ...
                                'Required variables:\n' ...
                                '  • ts_rx (timeseries) - tilt X (deg)\n' ...
                                '  • ts_ry (timeseries) - tilt Y (deg)\n' ...
                                '  • ts_z (timeseries) - vertical (m)\n\n' ...
                                'All must have matching time vectors.']);
            app.MIMO_PlaybackInstr = matlab.ui.control.Label('Parent', pbCtrlG, 'Text', instrText, ...
                'FontColor', [0.5 0.5 0.55], 'FontSize', 9, 'WordWrap', 'on');
            app.MIMO_PlaybackInstr.Layout.Row = 12; app.MIMO_PlaybackInstr.Layout.Column = [1 2];

            % Right panel: Data preview plot
            pbPlotPanel = uipanel(pbg,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            pbPlotG = uigridlayout(pbPlotPanel,[1 1],'Padding',2);
            app.MIMO_PlaybackPreviewAx = uiaxes(pbPlotG);
            app.MIMO_PlaybackPreviewAx.Color = app.CLR_BG1;
            title(app.MIMO_PlaybackPreviewAx,'Data Preview','Color',app.CLR_Gray);
            app.styleAxes(app.MIMO_PlaybackPreviewAx, 'Time (s)', 'Value');
        end

        %% ===================== SISO UPDATE =====================
        function updateSISO(app)
            try
                % Build plant TF
                [gn, gd] = app.getPlantTF();
                % Build PID TF
                [cn, cd] = app.getPIDTF();
                % Build filter TFs
                filts = cell(1,5);
                for i = 1:5
                    [fn, fd_f] = app.getFilterTF(i);
                    filts{i} = struct('num',fn,'den',fd_f);
                end
                % Build system
                sys = ControlTunerApp.buildSystemTF(gn, gd, cn, cd, filts);

                % Determine which TF to use for time sim
                isCL = strcmp(app.SISO_LoopMode.Value, 'Closed Loop');
                if isCL
                    simTF = sys.cl;
                else
                    simTF = sys.ol;
                end
                loopLabel = app.getLoopLabel();

                % Simulation params
                tEnd = max(app.SISO_Tend.Value, 0.1);
                Ts = max(app.SISO_Ts.Value, 1e-6);  % Sample time

                % Calculate frequency limits
                fMin = 0.01;  % Fixed at 0.01 Hz
                fMax = 1 / (2 * Ts);  % Nyquist frequency
                nPts = 2000; nFreq = 600;

                % Frequency array (log-spaced)
                wMin = fMin*2*pi; wMax = fMax*2*pi;
                freqs = logspace(log10(wMin), log10(wMax), nFreq);

                % Open-loop frequency response
                [mag, phase] = ControlTunerApp.freqResponse(sys.ol.n, sys.ol.d, freqs);
                bm = ControlTunerApp.bodeMetrics_calc(freqs, mag, phase);

                % State-space for simulation
                ss_sys = ControlTunerApp.tf2ss_manual(simTF.n, simTF.d);

                % Custom signal simulation
                uFn = app.buildSISOInputFn();
                x0 = app.parseSISOx0();
                [tSim, ySim, uSim, unstSim] = ControlTunerApp.simCustom_calc(ss_sys, uFn, tEnd, nPts, x0);

                % Plot Bode
                app.plotSISOBode(freqs, mag, phase, bm, fMin, fMax);

                % Plot Simulator
                app.plotSISOSimulator(tSim, ySim, uSim, loopLabel, unstSim);

                % Update metrics
                app.updateSISOMetrics(bm, tSim, ySim);

                % Update MSD animation data
                isMSD = strcmp(app.SISO_PlantModel.Value, 'Mass-Spring-Damper');
                if isMSD
                    app.AnimData = struct('t',tSim,'y',ySim,'u',uSim,'tEnd',tEnd);
                    maxAbs = max(abs(ySim(isfinite(ySim))));
                    if maxAbs < 1e-6, maxAbs = 1; end
                    app.MSD_Scale = min(2.0/maxAbs, 3);
                    app.drawMSD();
                else
                    app.AnimData = [];
                    cla(app.SISO_MSD_Ax);
                    title(app.SISO_MSD_Ax, 'Select Mass-Spring-Damper model', ...
                        'Color', app.CLR_Gray, 'FontSize', 11);
                end
            catch ex
                disp(['SISO Update Error: ' ex.message]);
            end
        end

        function plotSISOBode(app, freqs, mag, phase, bm, fMin, fMax)
            ax1 = app.SISO_MagAx; ax2 = app.SISO_PhaseAx;
            fHz = freqs / (2*pi);

            refClr = app.CLR_Grid;
            cla(ax1); hold(ax1,'on');
            plot(ax1, [fMin fMax], [0 0], '--', 'Color', refClr, 'LineWidth', 0.5);
            plot(ax1, fHz, mag, '-', 'Color', app.CLR_Amber, 'LineWidth', 2);
            if ~isnan(bm.gcf)
                plot(ax1, bm.gcf/(2*pi), 0, 'o', 'Color', app.CLR_Blue, 'MarkerSize', 8, ...
                    'MarkerFaceColor', app.CLR_Blue);
            end
            hold(ax1,'off');
            ax1.XScale = 'log'; xlim(ax1, [fMin fMax]);
            title(ax1, '|L(j\omega)| (dB)', 'Color', app.CLR_Gray);

            cla(ax2); hold(ax2,'on');
            plot(ax2, [fMin fMax], [-180 -180], '--', 'Color', refClr, 'LineWidth', 0.5);
            plot(ax2, fHz, phase, '-', 'Color', app.CLR_Amber, 'LineWidth', 2);
            if ~isnan(bm.gcf) && ~isnan(bm.pm)
                plot(ax2, bm.gcf/(2*pi), bm.pm-180, 'o', 'Color', app.CLR_Blue, ...
                    'MarkerSize', 8, 'MarkerFaceColor', app.CLR_Blue);
            end
            hold(ax2,'off');
            ax2.XScale = 'log'; xlim(ax2, [fMin fMax]);
            title(ax2, '\angle L(j\omega) (deg)', 'Color', app.CLR_Gray);
        end

        function plotSISOSimulator(app, t, y, u, loopLabel, unstable)
            ax = app.SISO_TimePlotAx;
            cla(ax); hold(ax,'on');
            plot(ax, t, u, '--', 'Color', app.CLR_Blue, 'LineWidth', 1.5);
            plot(ax, t, y, '-', 'Color', app.CLR_Amber, 'LineWidth', 2);
            hold(ax,'off');
            legend(ax, {'Input','Output'}, 'TextColor', app.CLR_Gray, ...
                'Color', app.CLR_BG2, 'EdgeColor', app.CLR_Grid, 'FontSize', 9);
            ttl = [loopLabel ' Response'];
            if unstable, ttl = [ttl ' (UNSTABLE)']; end
            title(ax, ttl, 'Color', app.CLR_Gray);
        end

        function zoomFitSISO(app)
            % Reset Bode plot x-axis to fit based on sample time (Nyquist)
            if isempty(app.SISO_Ts) || ~isvalid(app.SISO_Ts)
                return;
            end

            Ts = max(app.SISO_Ts.Value, 1e-6);
            fMin = 0.01;  % Fixed minimum
            fMax = 1 / (2 * Ts);  % Nyquist frequency

            xlim(app.SISO_MagAx, [fMin fMax]);
            xlim(app.SISO_PhaseAx, [fMin fMax]);
        end

        function zoomFitMIMO(app)
            % Reset Bode plot x-axis to fit based on sample time (Nyquist)
            if isempty(app.MIMO_Ts) || ~isvalid(app.MIMO_Ts)
                return;
            end

            Ts = max(app.MIMO_Ts.Value, 1e-6);
            fMin = 0.01;  % Fixed minimum
            fMax = 1 / (2 * Ts);  % Nyquist frequency

            xlim(app.MIMO_BodeMagAx, [fMin fMax]);
            xlim(app.MIMO_BodePhaseAx, [fMin fMax]);
        end

        function updateSISOMetrics(app, bm, ~, ~)
            tab = app.SISO_PlotTabs.SelectedTab;
            if strcmp(tab.Title, 'Bode Plot')
                gm_str = 'Inf'; pm_str = '--';
                gm_cls = ''; pm_cls = '';
                if ~isnan(bm.gm)
                    gm_str = sprintf('%.1f dB', bm.gm);
                end
                if ~isnan(bm.pm)
                    pm_str = sprintf('%.1f°', bm.pm);
                end
                gcf_str = '--'; pcf_str = '--';
                if ~isnan(bm.gcf)
                    gcf_str = sprintf('%.2f Hz', bm.gcf/(2*pi));
                end
                if ~isnan(bm.pcf)
                    pcf_str = sprintf('%.2f Hz', bm.pcf/(2*pi));
                end
                app.SISO_MetricsLabel.Text = sprintf(...
                    'GM: %s  |  PM: %s  |  f_{gc}: %s  |  f_{pc}: %s', ...
                    gm_str, pm_str, gcf_str, pcf_str);
            else
                isMSD = strcmp(app.SISO_PlantModel.Value, 'Mass-Spring-Damper');
                if isMSD
                    m = app.SISO_Mass.Value; c = app.SISO_Cdamp.Value; k = app.SISO_SpK.Value;
                    wn = sqrt(k/max(m,1e-6));
                    zeta = c / (2*sqrt(k*max(m,1e-6)));
                    app.SISO_MetricsLabel.Text = sprintf(...
                        'm=%.2f kg  c=%.2f Ns/m  k=%.2f N/m  \\omega_n=%.2f  \\zeta=%.3f',...
                        m, c, k, wn, zeta);
                else
                    app.SISO_MetricsLabel.Text = '';
                end
            end
        end

        %% ===================== MIMO UPDATE =====================
        function updateMIMO(app)
            try
                % Check if UI is initialized
                if isempty(app.MIMO_Tend) || ~isvalid(app.MIMO_Tend)
                    return;
                end

                % Simulation params
                tEnd = max(app.MIMO_Tend.Value, 0.1);
                Ts = max(app.MIMO_Ts.Value, 1e-6);  % Sample time

                % Calculate frequency limits
                fMin = 0.01;  % Fixed at 0.01 Hz
                fMax = 1 / (2 * Ts);  % Nyquist frequency
                nPts = 2000; nFreq = 600;

                % Frequency array (log-spaced)
                wMin = fMin*2*pi; wMax = fMax*2*pi;
                freqs = logspace(log10(wMin), log10(wMax), nFreq);

                % Build systems for 3 channels
                mag = cell(1,3); phase = cell(1,3);
                y = cell(1,3); u = cell(1,3);
                t = [];

                for ch = 1:3
                    % Build plant TF for this channel
                    [gn, gd] = app.getMIMOPlantTF(ch);
                    % Build PID TF for this channel
                    [cn, cd] = app.getMIMOPIDTF(ch);
                    % Build system (no filters for MIMO)
                    filts = {};
                    sys = ControlTunerApp.buildSystemTF(gn, gd, cn, cd, filts);

                    % Use closed-loop if PID enabled, else open-loop
                    if ~isempty(app.MIMO_PIDOn{ch}) && isvalid(app.MIMO_PIDOn{ch}) && ...
                            app.MIMO_PIDOn{ch}.Value
                        simTF = sys.cl;
                    else
                        simTF = sys.ol;
                    end

                    % Frequency response (open-loop for Bode)
                    [mag{ch}, phase{ch}] = ControlTunerApp.freqResponse(sys.ol.n, sys.ol.d, freqs);

                    % State-space for simulation
                    ss_sys = ControlTunerApp.tf2ss_manual(simTF.n, simTF.d);

                    % Custom signal simulation
                    uFn = app.buildMIMOInputFn(ch);
                    [t, y{ch}, u{ch}, ~] = ControlTunerApp.simCustom_calc(ss_sys, uFn, tEnd, nPts, []);
                end

                % Plot based on active tab
                tab = app.MIMO_PlotTabs.SelectedTab;
                if strcmp(tab.Title, 'Bode Plot')
                    app.plotMIMOBode(freqs, mag, phase);
                elseif strcmp(tab.Title, 'Time Plots')
                    app.plotMIMOTime(t, y, u);
                elseif strcmp(tab.Title, '3D View')
                    % Draw 3D disc visualization
                    app.drawMIMODisc3D();
                end

                % Store animation data and start animation
                app.MIMO_AnimData = struct('t',t,'z',y{1},'rx',y{2},'ry',y{3});
                if strcmp(tab.Title, '3D View')
                    app.restartMIMOAnim();
                end

            catch ex
                disp(['MIMO Update Error: ' ex.message]);
            end
        end

        function [num, den] = getMIMOPlantTF(app, ch)
            % Returns plant TF for channel ch (1=Z, 2=Rx, 3=Ry)
            % All use mass-spring-damper form: G(s) = 1/(ms^2 + cs + k)
            m = max(app.MIMO_Mass(ch), 1e-6);
            c = max(app.MIMO_Cdamp(ch), 0);
            k = max(app.MIMO_SpK(ch), 1e-6);
            num = 1;
            den = [k, c, m];
        end

        function [num, den] = getMIMOPIDTF(app, ch)
            % Returns PID TF for channel ch
            % Check if UI is initialized
            if isempty(app.MIMO_PIDOn{ch}) || ~isvalid(app.MIMO_PIDOn{ch}) || ...
                    ~app.MIMO_PIDOn{ch}.Value
                num = [1]; den = [1]; return;
            end
            Kp = app.MIMO_Kp{ch}.Value;
            fi = app.MIMO_fi{ch}.Value;
            fd = app.MIMO_fd{ch}.Value;
            Tf = max(app.MIMO_Tf{ch}.Value, 1e-6);
            wi = 2*pi*fi; wd = 2*pi*fd;
            Ki = Kp * wi;
            Kd = 0; if wd > 1e-15, Kd = Kp / wd; end

            if abs(Ki) < 1e-15 && abs(Kd) < 1e-15
                num = [max(Kp, 1e-10)]; den = [1];
            elseif abs(Ki) < 1e-15
                num = [Kp, Kp*Tf+Kd]; den = [1, Tf];
            else
                num = [Ki, Kp+Ki*Tf, Kp*Tf+Kd]; den = [0, 1, Tf];
            end
        end

        function uFn = buildMIMOInputFn(app, ch)
            % Returns input function for channel ch
            % Check if UI is initialized
            if isempty(app.MIMO_SigType{ch}) || ~isvalid(app.MIMO_SigType{ch})
                uFn = @(t) 0; return;
            end

            sig = app.MIMO_SigType{ch}.Value;

            % Special case: Reference tracking mode
            if strcmp(sig, 'Reference') && ~isempty(app.MIMO_RefPath)
                refData = app.MIMO_RefPath;
                switch ch
                    case 1  % Z channel
                        uFn = @(t) interp1(refData.t, refData.z, mod(t, refData.t(end)), 'linear', 0);
                    case 2  % Rx channel
                        uFn = @(t) interp1(refData.t, refData.rx, mod(t, refData.t(end)), 'linear', 0);
                    case 3  % Ry channel
                        uFn = @(t) interp1(refData.t, refData.ry, mod(t, refData.t(end)), 'linear', 0);
                    otherwise
                        uFn = @(t) 0;
                end
                return;
            end

            % Standard signal types
            amp = app.MIMO_SigAmp{ch}.Value;
            freq = max(app.MIMO_SigFreq{ch}.Value, 1e-6);
            td = app.MIMO_SigDelay{ch}.Value;
            duty = app.MIMO_SigDuty{ch}.Value / 100;

            switch sig
                case 'Step',     uFn = @(t) amp*(t>=td);
                case 'Ramp',     uFn = @(t) amp*max(t-td,0);
                case 'Sine',     uFn = @(t) amp*sin(2*pi*freq*t);
                case 'Square',   uFn = @(t) amp*(2*(mod(freq*t,1)<duty)-1);
                case 'Sawtooth', uFn = @(t) amp*(2*mod(freq*t,1)-1);
                otherwise,       uFn = @(t) 0;
            end
        end

        function plotMIMOBode(app, freqs, mag, phase)
            % Plots 3 overlaid Bode plots with color coding
            ax1 = app.MIMO_BodeMagAx; ax2 = app.MIMO_BodePhaseAx;
            fHz = freqs / (2*pi);

            % Calculate frequency limits from sample time
            Ts = max(app.MIMO_Ts.Value, 1e-6);
            fMin = 0.01;  % Fixed at 0.01 Hz
            fMax = 1 / (2 * Ts);  % Nyquist frequency

            refClr = app.CLR_Grid;
            channelNames = {'Z', 'Rx', 'Ry'};

            % Magnitude plot
            cla(ax1); hold(ax1,'on');
            plot(ax1, [fMin fMax], [0 0], '--', 'Color', refClr, 'LineWidth', 0.5, 'HandleVisibility', 'off');
            for ch = 1:3
                plot(ax1, fHz, mag{ch}, '-', 'Color', app.DOF_Colors{ch}, 'LineWidth', 2);
            end
            hold(ax1,'off');
            ax1.XScale = 'log'; xlim(ax1, [fMin fMax]);
            legend(ax1, channelNames, 'TextColor', app.CLR_Gray, ...
                'Color', app.CLR_BG2, 'EdgeColor', app.CLR_Grid, 'FontSize', 9);
            title(ax1, '|L(j\omega)| (dB)', 'Color', app.CLR_Gray);

            % Phase plot
            cla(ax2); hold(ax2,'on');
            plot(ax2, [fMin fMax], [-180 -180], '--', 'Color', refClr, 'LineWidth', 0.5, 'HandleVisibility', 'off');
            for ch = 1:3
                plot(ax2, fHz, phase{ch}, '-', 'Color', app.DOF_Colors{ch}, 'LineWidth', 2);
            end
            hold(ax2,'off');
            ax2.XScale = 'log'; xlim(ax2, [fMin fMax]);
            legend(ax2, channelNames, 'TextColor', app.CLR_Gray, ...
                'Color', app.CLR_BG2, 'EdgeColor', app.CLR_Grid, 'FontSize', 9);
            title(ax2, '\angle L(j\omega) (deg)', 'Color', app.CLR_Gray);
        end

        function plotMIMOTime(app, t, y, u)
            % Plots time responses for 3 channels
            ax = app.MIMO_TimeAx;
            channelNames = {'Z', 'Rx', 'Ry'};

            cla(ax); hold(ax,'on');
            % Plot inputs (dashed)
            for ch = 1:3
                plot(ax, t, u{ch}, '--', 'Color', app.DOF_Colors{ch}, 'LineWidth', 1);
            end
            % Plot outputs (solid)
            for ch = 1:3
                plot(ax, t, y{ch}, '-', 'Color', app.DOF_Colors{ch}, 'LineWidth', 2);
            end
            hold(ax,'off');

            % Create legend entries
            legEntries = cell(1,6);
            for ch = 1:3
                legEntries{ch} = [channelNames{ch} ' input'];
                legEntries{ch+3} = [channelNames{ch} ' output'];
            end
            legend(ax, legEntries, 'TextColor', app.CLR_Gray, ...
                'Color', app.CLR_BG2, 'EdgeColor', app.CLR_Grid, 'FontSize', 8);
            title(ax, 'Time Domain Response', 'Color', app.CLR_Gray);
        end

        function toggleMIMOAnim(app)
            app.AnimPaused = ~app.AnimPaused;
            if app.AnimPaused
                app.MIMO_PlayBtn.Text = 'Play';
                if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                    stop(app.AnimTimer);
                end
            else
                app.MIMO_PlayBtn.Text = 'Pause';
                app.AnimStartTic = tic;
                if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                    start(app.AnimTimer);
                end
            end
        end

        function restartMIMOAnim(app)
            if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                stop(app.AnimTimer); delete(app.AnimTimer);
            end
            if isempty(app.MIMO_AnimData), return; end
            app.AnimPaused = false;
            app.MIMO_PlayBtn.Text = 'Pause';
            app.AnimStartTic = tic;
            app.AnimTimer = timer('ExecutionMode','fixedRate','Period',0.04,...
                'TimerFcn',@(~,~) app.mimoAnimCallback(),...
                'ErrorFcn',@(~,~) []);
            start(app.AnimTimer);
        end

        function mimoAnimCallback(app)
            if isempty(app.MIMO_AnimData) || ~isvalid(app.Fig), return; end
            if app.AnimPaused, return; end
            elapsed = toc(app.AnimStartTic) * app.AnimSpeed;
            tEnd = app.MIMO_AnimData.t(end);
            tMod = mod(elapsed, tEnd);

            % Interpolate 3 channels
            idx = tMod / tEnd * (length(app.MIMO_AnimData.t)-1) + 1;
            i0 = max(1, min(floor(idx), length(app.MIMO_AnimData.t)-1));
            alpha = idx - floor(idx);

            % Helper function for interpolation
            interp1val = @(arr, i0, alpha) arr(i0)*(1-alpha) + arr(min(i0+1,end))*alpha;

            z  = interp1val(app.MIMO_AnimData.z, i0, alpha);
            rx = interp1val(app.MIMO_AnimData.rx, i0, alpha) * pi/180;  % deg to rad
            ry = interp1val(app.MIMO_AnimData.ry, i0, alpha) * pi/180;

            if ~isfinite(z), z = 0; end
            if ~isfinite(rx), rx = 0; end
            if ~isfinite(ry), ry = 0; end

            % Apply magnification factor to tilt angles
            mag = 1.0;
            if ~isempty(app.MIMO_MagnificationField) && isvalid(app.MIMO_MagnificationField)
                mag = app.MIMO_MagnificationField.Value;
            end
            rx = rx * mag;
            ry = ry * mag;

            % Update 3D disc position
            app.updateMIMODisc3DPosition(z, rx, ry);

            % Update time label
            app.MIMO_TimeLabel.Text = sprintf('%.2fs / %.1fs', tMod, tEnd);
        end

        function onMIMOPlantChanged(app, ch, param, val)
            % Update plant parameter for channel ch
            switch param
                case 'Mass'
                    app.MIMO_Mass(ch) = val;
                case 'Cdamp'
                    app.MIMO_Cdamp(ch) = val;
                case 'SpK'
                    app.MIMO_SpK(ch) = val;
            end
            app.updateMIMO();
        end

        %% ===================== MIMO UI HELPERS =====================
        %% ===================== MSD DRAWING =====================
        function drawMSD(app)
            ax = app.SISO_MSD_Ax;
            cla(ax); hold(ax,'on');
            wallX = -4; eqX = 0; massW = 1.0; massH = 1.0;
            springY = 0.6; dampY = -0.3;

            % Wall
            wallClr = iif(app.DarkMode, [0.32 0.32 0.35], [0.70 0.70 0.73]);
            hatchClr = iif(app.DarkMode, [0.44 0.44 0.48], [0.55 0.55 0.58]);
            fill(ax, wallX+[-0.3 0 0 -0.3], [-0.8 -0.8 1.4 1.4], ...
                wallClr, 'EdgeColor', 'none');
            % Hatching
            for i = 0:5
                yy = -0.6 + i*0.4;
                plot(ax, [wallX-0.3 wallX], [yy yy+0.25], '-', 'Color', hatchClr);
            end

            % Spring (zigzag)
            nZigs = 16;
            sx = linspace(wallX, eqX-massW/2, nZigs*2+2);
            sy = ones(size(sx)) * springY;
            for j = 2:length(sx)-1
                sy(j) = springY + (-1)^j * 0.15;
            end
            app.MSD_SpringObj = plot(ax, sx, sy, '-', 'Color', app.CLR_Green, 'LineWidth', 2);

            % Damper housing
            dW = 1.2; dH = 0.35;
            cx = wallX + 0.5; cy = dampY;
            app.MSD_DampHouseObj = fill(ax, cx+[0 dW dW 0], cy+[-dH/2 -dH/2 dH/2 dH/2], ...
                app.CLR_Blue, 'FaceAlpha', 0.4, 'EdgeColor', app.CLR_Blue);
            % Damper rod
            rodClr = iif(app.DarkMode, [0.63 0.63 0.67], [0.45 0.45 0.50]);
            app.MSD_DampRodObj = plot(ax, [cx+dW eqX-massW/2], [dampY dampY], '-', ...
                'Color', rodClr, 'LineWidth', 3);

            % Mass block
            app.MSD_MassObj = fill(ax, eqX+[-massW/2 massW/2 massW/2 -massW/2], ...
                [-massH/2 -massH/2 massH/2 massH/2], ...
                app.CLR_Amber, 'EdgeColor', [0.85 0.53 0.02], 'LineWidth', 1.5);
            app.MSD_MassText = text(ax, eqX, 0, 'm', 'HorizontalAlignment', 'center', ...
                'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.1]);

            % Force arrow
            app.MSD_ForceObj = plot(ax, [eqX+massW/2+0.1 eqX+massW/2+0.8], [0 0], '->', ...
                'Color', app.CLR_Red, 'LineWidth', 2.5, 'MarkerSize', 8);

            % Ground
            gndClr = iif(app.DarkMode, [0.25 0.25 0.27], [0.65 0.65 0.68]);
            plot(ax, [-5 4], [-0.8 -0.8], '-', 'Color', gndClr, 'LineWidth', 1);

            hold(ax,'off');
            xlim(ax, [-5 4]); ylim(ax, [-1.2 1.8]);
            ax.XTick = []; ax.YTick = [];
            title(ax, 'Mass-Spring-Damper', 'Color', app.CLR_Gray, 'FontSize', 11);

            % Start animation
            app.restartAnim();
        end

        function updateMSDPosition(app, massX)
            if isempty(app.MSD_MassObj) || ~isvalid(app.MSD_MassObj), return; end
            wallX = -4; massW = 1.0; massH = 1.0;
            springY = 0.6; dampY = -0.3;

            % Update mass
            app.MSD_MassObj.XData = massX + [-massW/2 massW/2 massW/2 -massW/2];
            app.MSD_MassText.Position = [massX 0 0];

            % Update spring
            nZigs = 16;
            sx = linspace(wallX, massX-massW/2, nZigs*2+2);
            sy = ones(size(sx)) * springY;
            for j = 2:length(sx)-1
                sy(j) = springY + (-1)^j * 0.15;
            end
            app.MSD_SpringObj.XData = sx;
            app.MSD_SpringObj.YData = sy;

            % Update damper rod
            app.MSD_DampRodObj.XData = [wallX+1.7 massX-massW/2];

            % Update force arrow
            app.MSD_ForceObj.XData = [massX+massW/2+0.1 massX+massW/2+0.8];
        end

        function toggleAnim(app)
            app.AnimPaused = ~app.AnimPaused;
            if app.AnimPaused
                app.SISO_PlayBtn.Text = 'Play';
                if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                    stop(app.AnimTimer);
                end
            else
                app.SISO_PlayBtn.Text = 'Pause';
                app.AnimStartTic = tic;
                if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                    start(app.AnimTimer);
                end
            end
        end

        function restartAnim(app)
            if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                stop(app.AnimTimer); delete(app.AnimTimer);
            end
            if isempty(app.AnimData), return; end
            app.AnimPaused = false;
            app.SISO_PlayBtn.Text = 'Pause';
            app.AnimStartTic = tic;
            app.AnimTimer = timer('ExecutionMode','fixedRate','Period',0.04,...
                'TimerFcn',@(~,~) app.animCallback(),...
                'ErrorFcn',@(~,~) []);
            start(app.AnimTimer);
        end

        function onSpeedChanged(app)
            val = app.SISO_SpeedDrop.Value;
            app.AnimSpeed = str2double(strrep(val,'x',''));
        end

        function animCallback(app)
            if isempty(app.AnimData) || ~isvalid(app.Fig), return; end
            if app.AnimPaused, return; end
            elapsed = toc(app.AnimStartTic) * app.AnimSpeed;
            tMod = mod(elapsed, app.AnimData.tEnd);

            % Interpolate position
            idx = tMod / app.AnimData.tEnd * (length(app.AnimData.y)-1) + 1;
            i0 = max(1, min(floor(idx), length(app.AnimData.y)-1));
            alpha = idx - floor(idx);
            yVal = app.AnimData.y(i0)*(1-alpha) + app.AnimData.y(min(i0+1,end))*alpha;
            if ~isfinite(yVal), yVal = 0; end

            massX = yVal * app.MSD_Scale;
            app.updateMSDPosition(massX);

            app.SISO_TimeLabel.Text = sprintf('%.2fs / %.1fs', tMod, app.AnimData.tEnd);
        end

        %% ===================== MIMO 3D VISUALIZATION =====================
        function drawMIMODisc3D(app)
            ax = app.MIMO_Disc3DAx;
            cla(ax); hold(ax,'on');

            % Base plane
            [Xbase, Ybase] = meshgrid([-1 1], [-1 1]);
            Zbase = zeros(size(Xbase)) - 0.5;
            app.MIMO_BaseObj = surf(ax, Xbase, Ybase, Zbase, ...
                'FaceColor', [0.7 0.7 0.7], 'EdgeColor','none','FaceAlpha',0.3);

            % Disc (closed cylinder) - opaque with shiny top surface
            [X, Y, Z] = cylinder(0.5, 32);
            Z = Z * 0.1 - 0.05;  % Thickness 0.1m centered

            % Create disc as 3 surfaces: side, bottom cap, top cap
            app.MIMO_DiscObj = cell(1,3);

            % Side surface
            app.MIMO_DiscObj{1} = surf(ax, X, Y, Z, ...
                'FaceColor', app.CLR_Amber, 'EdgeColor', 'none', ...
                'FaceAlpha', 1.0, ...
                'SpecularStrength', 0.6, 'SpecularExponent', 15, ...
                'AmbientStrength', 0.4, 'DiffuseStrength', 0.6);

            % Bottom cap (darker, less shiny)
            theta = linspace(0, 2*pi, 33);
            xCap = [0, 0.5*cos(theta)];
            yCap = [0, 0.5*sin(theta)];
            zCap = ones(size(xCap)) * (-0.05);
            app.MIMO_DiscObj{2} = fill3(ax, xCap, yCap, zCap, app.CLR_Amber, ...
                'EdgeColor', 'none', 'FaceAlpha', 1.0, ...
                'SpecularStrength', 0.3, 'SpecularExponent', 10, ...
                'AmbientStrength', 0.3, 'DiffuseStrength', 0.7);

            % Top cap (shiny!)
            zCap = ones(size(xCap)) * 0.05;
            app.MIMO_DiscObj{3} = fill3(ax, xCap, yCap, zCap, app.CLR_Amber, ...
                'EdgeColor', 'none', 'FaceAlpha', 1.0, ...
                'SpecularStrength', 0.95, 'SpecularExponent', 30, ...
                'AmbientStrength', 0.3, 'DiffuseStrength', 0.5);

            % 4 Springs at corners - realistic tubular metal springs
            springPos = [0.35 0.35; -0.35 0.35; -0.35 -0.35; 0.35 -0.35];
            app.MIMO_SpringObjs = cell(1,4);

            for i = 1:4
                % Spring parameters
                nTurns = 8;  % Number of coils
                nPoints = nTurns * 20;  % Points along helix (20 per turn)
                springRadius = 0.04;  % Radius of the helix
                wireRadius = 0.008;   % Thickness of the wire
                nCircle = 12;         % Points around wire cross-section

                % Helical centerline from base to disc
                theta = linspace(0, 2*pi*nTurns, nPoints);
                xCenter = springPos(i,1) + springRadius*cos(theta);
                yCenter = springPos(i,2) + springRadius*sin(theta);
                zCenter = linspace(-0.5, 0, nPoints);

                % Create tubular spring using cylindrical coordinates
                % Angle around wire cross-section
                phi = linspace(0, 2*pi, nCircle);

                % Initialize surface matrices
                X = zeros(nPoints, nCircle);
                Y = zeros(nPoints, nCircle);
                Z = zeros(nPoints, nCircle);

                % Build tube surface
                for j = 1:nPoints
                    % Tangent vector along helix
                    if j < nPoints
                        tangent = [xCenter(j+1)-xCenter(j);
                                   yCenter(j+1)-yCenter(j);
                                   zCenter(j+1)-zCenter(j)];
                    else
                        tangent = [xCenter(j)-xCenter(j-1);
                                   yCenter(j)-yCenter(j-1);
                                   zCenter(j)-zCenter(j-1)];
                    end
                    tangent = tangent / norm(tangent);

                    % Create perpendicular circle
                    if abs(tangent(3)) < 0.99
                        perp1 = cross(tangent, [0;0;1]);
                    else
                        perp1 = cross(tangent, [1;0;0]);
                    end
                    perp1 = perp1 / norm(perp1);
                    perp2 = cross(tangent, perp1);
                    perp2 = perp2 / norm(perp2);

                    % Wire cross-section
                    for k = 1:nCircle
                        offset = wireRadius * (cos(phi(k))*perp1 + sin(phi(k))*perp2);
                        X(j,k) = xCenter(j) + offset(1);
                        Y(j,k) = yCenter(j) + offset(2);
                        Z(j,k) = zCenter(j) + offset(3);
                    end
                end

                % Create metallic spring surface
                col = app.DOF_Colors{mod(i-1,3)+1};
                metalColor = col * 0.7 + [0.3 0.3 0.3];  % Metallic tint

                app.MIMO_SpringObjs{i} = surf(ax, X, Y, Z, ...
                    'FaceColor', metalColor, 'EdgeColor', 'none', ...
                    'FaceAlpha', 1.0, ...
                    'SpecularStrength', 0.8, 'SpecularExponent', 20, ...
                    'AmbientStrength', 0.3, 'DiffuseStrength', 0.6);
            end

            % Axis settings
            axis(ax, 'equal');
            xlim(ax, [-1 1]); ylim(ax, [-1 1]); zlim(ax, [-0.8 1.5]);
            view(ax, 45, 20);  % Azimuth, elevation
            xlabel(ax, 'X', 'Color', app.CLR_Gray);
            ylabel(ax, 'Y', 'Color', app.CLR_Gray);
            zlabel(ax, 'Z', 'Color', app.CLR_Gray);
            grid(ax, 'on');
            ax.GridColor = app.CLR_Grid;
            ax.XColor = [0.4 0.4 0.42];
            ax.YColor = [0.4 0.4 0.42];
            ax.ZColor = [0.4 0.4 0.42];
            title(ax, '3-DoF Tiltable Platform', 'Color', app.CLR_Gray);

            % Add lighting for shiny surface effect
            light(ax, 'Position', [2 2 3], 'Style', 'local');
            light(ax, 'Position', [-2 -2 3], 'Style', 'local', 'Color', [0.6 0.6 0.6]);
            lighting(ax, 'gouraud');  % Smooth lighting
            material(ax, 'shiny');

            % Coordinate system axes at disc center
            axisLength = 0.3;  % Length of coordinate arrows
            app.MIMO_CoordAxes = cell(1,3);

            % X-axis (red)
            app.MIMO_CoordAxes{1} = quiver3(ax, 0, 0, 0, axisLength, 0, 0, ...
                'Color', [0.8 0.2 0.2], 'LineWidth', 2.5, 'MaxHeadSize', 0.5);

            % Y-axis (green)
            app.MIMO_CoordAxes{2} = quiver3(ax, 0, 0, 0, 0, axisLength, 0, ...
                'Color', [0.2 0.8 0.2], 'LineWidth', 2.5, 'MaxHeadSize', 0.5);

            % Z-axis (blue)
            app.MIMO_CoordAxes{3} = quiver3(ax, 0, 0, 0, 0, 0, axisLength, ...
                'Color', [0.2 0.2 0.8], 'LineWidth', 2.5, 'MaxHeadSize', 0.5);

            % Position display text
            app.MIMO_PosText = text(ax, -0.8, -0.8, 1.3, '', ...
                'FontSize', 10, 'FontName', 'Courier', 'Color', app.CLR_Gray, ...
                'BackgroundColor', [app.CLR_BG1 0.8], 'EdgeColor', app.CLR_Grid, ...
                'Margin', 4, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'top');

            hold(ax,'off');
        end

        function updateMIMODisc3DPosition(app, z, rx, ry)
            % z: vertical position (m)
            % rx, ry: rotations (radians)

            if isempty(app.MIMO_DiscObj)
                return;
            end

            % Create rotation matrices
            Rx = [1 0 0; 0 cos(rx) -sin(rx); 0 sin(rx) cos(rx)];
            Ry = [cos(ry) 0 sin(ry); 0 1 0; -sin(ry) 0 cos(ry)];
            R = Ry * Rx;  % Combined rotation

            % Update side surface
            [X, Y, Z] = cylinder(0.5, 32);
            Z = Z * 0.1 - 0.05;
            for i = 1:numel(X)
                v = R * [X(i); Y(i); Z(i)];
                X(i) = v(1);
                Y(i) = v(2);
                Z(i) = v(3) + z;
            end
            if iscell(app.MIMO_DiscObj) && isvalid(app.MIMO_DiscObj{1})
                set(app.MIMO_DiscObj{1}, 'XData', X, 'YData', Y, 'ZData', Z);
            end

            % Update bottom cap
            theta = linspace(0, 2*pi, 33);
            xCap = [0, 0.5*cos(theta)];
            yCap = [0, 0.5*sin(theta)];
            zCap = ones(size(xCap)) * (-0.05);
            for i = 1:numel(xCap)
                v = R * [xCap(i); yCap(i); zCap(i)] + [0; 0; z];
                xCap(i) = v(1);
                yCap(i) = v(2);
                zCap(i) = v(3);
            end
            if iscell(app.MIMO_DiscObj) && length(app.MIMO_DiscObj) >= 2 && isvalid(app.MIMO_DiscObj{2})
                set(app.MIMO_DiscObj{2}, 'XData', xCap, 'YData', yCap, 'ZData', zCap);
            end

            % Update top cap
            theta = linspace(0, 2*pi, 33);
            xCap = [0, 0.5*cos(theta)];
            yCap = [0, 0.5*sin(theta)];
            zCap = ones(size(xCap)) * 0.05;
            for i = 1:numel(xCap)
                v = R * [xCap(i); yCap(i); zCap(i)] + [0; 0; z];
                xCap(i) = v(1);
                yCap(i) = v(2);
                zCap(i) = v(3);
            end
            if iscell(app.MIMO_DiscObj) && length(app.MIMO_DiscObj) >= 3 && isvalid(app.MIMO_DiscObj{3})
                set(app.MIMO_DiscObj{3}, 'XData', xCap, 'YData', yCap, 'ZData', zCap);
            end

            % Update tubular springs
            springPos = [0.35 0.35; -0.35 0.35; -0.35 -0.35; 0.35 -0.35];
            for i = 1:4
                % Top attachment point on disc (after rotation and translation)
                vtop = R * [springPos(i,1); springPos(i,2); 0] + [0; 0; z];

                % Spring parameters - FIXED number of turns (realistic physics)
                nTurns = 8;  % Constant number of coils
                nPoints = nTurns * 20;  % 20 points per turn for smooth rendering
                springRadius = 0.04;    % Radius of the helix
                wireRadius = 0.008;     % Wire thickness
                nCircle = 12;           % Points around wire cross-section

                % Calculate actual spring length (vertical distance)
                springLength = vtop(3) - (-0.5);  % From base (-0.5) to top attachment

                % REALISTIC SPRING COMPRESSION/EXTENSION:
                % - Fixed number of turns (nTurns = 8)
                % - Pitch (distance per turn) = springLength / nTurns
                % - When compressed (small springLength): tight coils, high turns/meter
                % - When extended (large springLength): loose coils, low turns/meter

                % Helical centerline from base to disc top attachment
                theta = linspace(0, 2*pi*nTurns, nPoints);  % Fixed number of turns!
                xCenter = springPos(i,1) + (vtop(1)-springPos(i,1))*linspace(0,1,nPoints)' + ...
                          springRadius*cos(theta)';
                yCenter = springPos(i,2) + (vtop(2)-springPos(i,2))*linspace(0,1,nPoints)' + ...
                          springRadius*sin(theta)';
                zCenter = linspace(-0.5, vtop(3), nPoints)';

                % Build tube surface
                phi = linspace(0, 2*pi, nCircle);
                X = zeros(nPoints, nCircle);
                Y = zeros(nPoints, nCircle);
                Z = zeros(nPoints, nCircle);

                for j = 1:nPoints
                    % Tangent vector
                    if j < nPoints
                        tangent = [xCenter(j+1)-xCenter(j);
                                   yCenter(j+1)-yCenter(j);
                                   zCenter(j+1)-zCenter(j)];
                    else
                        tangent = [xCenter(j)-xCenter(j-1);
                                   yCenter(j)-yCenter(j-1);
                                   zCenter(j)-zCenter(j-1)];
                    end
                    tangent = tangent / norm(tangent);

                    % Perpendicular vectors
                    if abs(tangent(3)) < 0.99
                        perp1 = cross(tangent, [0;0;1]);
                    else
                        perp1 = cross(tangent, [1;0;0]);
                    end
                    perp1 = perp1 / norm(perp1);
                    perp2 = cross(tangent, perp1);

                    % Wire cross-section
                    for k = 1:nCircle
                        offset = wireRadius * (cos(phi(k))*perp1 + sin(phi(k))*perp2);
                        X(j,k) = xCenter(j) + offset(1);
                        Y(j,k) = yCenter(j) + offset(2);
                        Z(j,k) = zCenter(j) + offset(3);
                    end
                end

                % Update spring surface
                if ~isempty(app.MIMO_SpringObjs{i}) && isvalid(app.MIMO_SpringObjs{i})
                    set(app.MIMO_SpringObjs{i}, 'XData', X, 'YData', Y, 'ZData', Z);
                end
            end

            % Update coordinate system axes (rotate with disc)
            if ~isempty(app.MIMO_CoordAxes) && iscell(app.MIMO_CoordAxes)
                axisLength = 0.3;

                % Original axis directions
                xAxis = [axisLength; 0; 0];
                yAxis = [0; axisLength; 0];
                zAxis = [0; 0; axisLength];

                % Rotate axes
                xAxisRot = R * xAxis;
                yAxisRot = R * yAxis;
                zAxisRot = R * zAxis;

                % Update X-axis (red)
                if length(app.MIMO_CoordAxes) >= 1 && ~isempty(app.MIMO_CoordAxes{1}) && isvalid(app.MIMO_CoordAxes{1})
                    set(app.MIMO_CoordAxes{1}, 'XData', 0, 'YData', 0, 'ZData', z, ...
                        'UData', xAxisRot(1), 'VData', xAxisRot(2), 'WData', xAxisRot(3));
                end

                % Update Y-axis (green)
                if length(app.MIMO_CoordAxes) >= 2 && ~isempty(app.MIMO_CoordAxes{2}) && isvalid(app.MIMO_CoordAxes{2})
                    set(app.MIMO_CoordAxes{2}, 'XData', 0, 'YData', 0, 'ZData', z, ...
                        'UData', yAxisRot(1), 'VData', yAxisRot(2), 'WData', yAxisRot(3));
                end

                % Update Z-axis (blue)
                if length(app.MIMO_CoordAxes) >= 3 && ~isempty(app.MIMO_CoordAxes{3}) && isvalid(app.MIMO_CoordAxes{3})
                    set(app.MIMO_CoordAxes{3}, 'XData', 0, 'YData', 0, 'ZData', z, ...
                        'UData', zAxisRot(1), 'VData', zAxisRot(2), 'WData', zAxisRot(3));
                end
            end

            % Update position text display
            if ~isempty(app.MIMO_PosText) && isvalid(app.MIMO_PosText)
                rxDeg = rx * 180/pi;  % Convert to degrees
                ryDeg = ry * 180/pi;  % Convert to degrees
                posStr = sprintf('Rx: %+7.2f°\nRy: %+7.2f°\nZ:  %+7.4f m', rxDeg, ryDeg, z);
                set(app.MIMO_PosText, 'String', posStr);
            end
        end

        function updateMIMOPathDescription(app)
            % Update description text based on selected path type
            if isempty(app.MIMO_PathType) || ~isvalid(app.MIMO_PathType)
                return;
            end

            pathType = app.MIMO_PathType.Value;
            angle = app.MIMO_PathAngle.Value;
            freq = app.MIMO_PathFreq.Value;

            % Show/hide spiral Z rate field based on path type
            isSpiral = strcmp(pathType, 'Spiral Up');
            if ~isempty(app.MIMO_SpiralZRate) && isvalid(app.MIMO_SpiralZRate)
                app.MIMO_SpiralZRate.Visible = tf2onoff(isSpiral);
            end
            if ~isempty(app.MIMO_SpiralZRateLabel) && isvalid(app.MIMO_SpiralZRateLabel)
                app.MIMO_SpiralZRateLabel.Visible = tf2onoff(isSpiral);
            end

            switch pathType
                case 'Circular Tilt'
                    desc = sprintf(['Maintains a constant %.1f° tilt while rotating\n' ...
                                   'around the Z-axis at %.2f Hz.\n\n' ...
                                   'Rx(t) = %.1f·cos(2πft)\n' ...
                                   'Ry(t) = %.1f·sin(2πft)\n' ...
                                   'Z(t) = 0'], ...
                                   angle, freq, angle, angle);
                case 'Figure-8'
                    desc = sprintf(['Creates a figure-8 pattern with %.1f° max tilt.\n\n' ...
                                   'Rx(t) = %.1f·sin(2πft)\n' ...
                                   'Ry(t) = %.1f·sin(4πft)\n' ...
                                   'Z(t) = 0'], ...
                                   angle, angle, angle);
                case 'Spiral Up'
                    zRate = 0.05;  % Default
                    if ~isempty(app.MIMO_SpiralZRate) && isvalid(app.MIMO_SpiralZRate)
                        zRate = app.MIMO_SpiralZRate.Value;
                    end
                    desc = sprintf(['Spirals upward while tilting %.1f° at %.2f Hz.\n\n' ...
                                   'Rx(t) = %.1f·cos(2πft)\n' ...
                                   'Ry(t) = %.1f·sin(2πft)\n' ...
                                   'Z(t) = %.3f·t'], ...
                                   angle, freq, angle, angle, zRate);
                case 'Cone Trace'
                    desc = sprintf(['Traces a cone with %.1f° tilt at %.2f Hz,\n' ...
                                   'oscillating vertically.\n\n' ...
                                   'Rx(t) = %.1f·cos(2πft)\n' ...
                                   'Ry(t) = %.1f·sin(2πft)\n' ...
                                   'Z(t) = 0.1·sin(2πft)'], ...
                                   angle, freq, angle, angle);
                otherwise
                    desc = 'Unknown path type';
            end

            app.MIMO_PathDesc.Text = desc;
        end

        function executeMIMOPath(app)
            % Execute the selected reference tracking path
            try
                % Get path parameters
                pathType = app.MIMO_PathType.Value;
                angle = app.MIMO_PathAngle.Value;  % degrees
                freq = app.MIMO_PathFreq.Value;     % Hz
                duration = app.MIMO_PathDuration.Value;  % seconds

                % Generate time vector
                dt = 0.01;  % 10ms timestep
                t = 0:dt:duration;

                % Generate reference trajectories based on path type
                switch pathType
                    case 'Circular Tilt'
                        % Constant tilt rotating around Z-axis
                        rxRef = angle * cos(2*pi*freq*t);  % degrees
                        ryRef = angle * sin(2*pi*freq*t);  % degrees
                        zRef = zeros(size(t));             % meters

                    case 'Figure-8'
                        % Figure-8 pattern
                        rxRef = angle * sin(2*pi*freq*t);
                        ryRef = angle * sin(4*pi*freq*t);
                        zRef = zeros(size(t));

                    case 'Spiral Up'
                        % Spiral upward
                        rxRef = angle * cos(2*pi*freq*t);
                        ryRef = angle * sin(2*pi*freq*t);

                        % Get Z rise rate (default 0.05 m/s if not set)
                        zRate = 0.05;
                        if ~isempty(app.MIMO_SpiralZRate) && isvalid(app.MIMO_SpiralZRate)
                            zRate = app.MIMO_SpiralZRate.Value;
                        end
                        zRef = zRate * t;  % Linear vertical rise

                    case 'Cone Trace'
                        % Cone with vertical oscillation
                        rxRef = angle * cos(2*pi*freq*t);
                        ryRef = angle * sin(2*pi*freq*t);
                        zRef = 0.1 * sin(2*pi*freq*t);

                    otherwise
                        error('Unknown path type: %s', pathType);
                end

                % Preview the path in the reference tracking axes
                ax = app.MIMO_RefTrackAx;
                cla(ax); hold(ax, 'on');

                % Plot 3D reference path
                plot3(ax, rxRef, ryRef, zRef, 'LineWidth', 2, 'Color', app.CLR_Amber);
                scatter3(ax, rxRef(1), ryRef(1), zRef(1), 100, 'g', 'filled');  % Start
                scatter3(ax, rxRef(end), ryRef(end), zRef(end), 100, 'r', 'filled');  % End

                xlabel(ax, 'Rx (deg)'); ylabel(ax, 'Ry (deg)'); zlabel(ax, 'Z (m)');
                title(ax, sprintf('%s Reference Path', pathType), 'Color', app.CLR_Gray);
                grid(ax, 'on');
                axis(ax, 'equal');
                view(ax, 45, 20);
                hold(ax, 'off');

                % Store reference trajectories for tracking visualization BEFORE updating UI
                app.MIMO_RefPath = struct('t', t, 'rx', rxRef, 'ry', ryRef, 'z', zRef);

                % Update signal generators for each channel to track the reference
                % Channel 1: Z
                app.MIMO_SigType{1}.Value = 'Reference';
                app.MIMO_SigAmp{1}.Value = max(abs(zRef));
                app.MIMO_SigFreq{1}.Value = freq;

                % Channel 2: Rx
                app.MIMO_SigType{2}.Value = 'Reference';
                app.MIMO_SigAmp{2}.Value = angle;
                app.MIMO_SigFreq{2}.Value = freq;

                % Channel 3: Ry
                app.MIMO_SigType{3}.Value = 'Reference';
                app.MIMO_SigAmp{3}.Value = angle;
                app.MIMO_SigFreq{3}.Value = freq;

                % Enable all PID controllers for tracking
                for ch = 1:3
                    if ~isempty(app.MIMO_PIDOn{ch}) && isvalid(app.MIMO_PIDOn{ch})
                        app.MIMO_PIDOn{ch}.Value = true;
                    end
                end

                % Update the MIMO simulation with new parameters
                app.updateMIMO();

                % Switch to 3D View tab to see the result
                app.MIMO_PlotTabs.SelectedTab = app.MIMO_PlotTabs.Children(2);  % 3D View tab

                disp(['Reference tracking path "' pathType '" loaded successfully.']);

            catch ex
                disp(['Execute Path Error: ' ex.message]);
            end
        end

        function playbackMIMOTrajectory(app, t, rx, ry, z)
            % Playback custom time-domain trajectory data
            % Inputs:
            %   t  - time vector (seconds)
            %   rx - tilt around X-axis (degrees)
            %   ry - tilt around Y-axis (degrees)
            %   z  - vertical position (meters)
            %
            % Example usage:
            %   t = 0:0.01:10;
            %   rx = 5*sin(2*pi*0.5*t);
            %   ry = 5*cos(2*pi*0.5*t);
            %   z = 0.1*sin(2*pi*0.2*t);
            %   app.playbackMIMOTrajectory(t, rx, ry, z);

            try
                % Validate inputs
                if length(t) ~= length(rx) || length(t) ~= length(ry) || length(t) ~= length(z)
                    error('All input vectors must have the same length');
                end

                % Store trajectory data
                app.MIMO_AnimData = struct('t', t, 'rx', rx, 'ry', ry, 'z', z);

                % Switch to 3D View tab
                if ~isempty(app.MIMO_PlotTabs) && isvalid(app.MIMO_PlotTabs)
                    for i = 1:length(app.MIMO_PlotTabs.Children)
                        if strcmp(app.MIMO_PlotTabs.Children(i).Title, '3D View')
                            app.MIMO_PlotTabs.SelectedTab = app.MIMO_PlotTabs.Children(i);
                            break;
                        end
                    end
                end

                % Redraw 3D scene if needed
                if isempty(app.MIMO_DiscObj)
                    app.drawMIMODisc3D();
                end

                % Start animation
                app.restartMIMOAnim();

                disp('Custom trajectory playback started.');
            catch ex
                disp(['Playback Error: ' ex.message]);
            end
        end

        function loadMIMOTimeseries(app)
            % Load timeseries data from MATLAB workspace
            % Expected variables: ts_rx, ts_ry, ts_z (all timeseries objects)

            try
                % Check if required variables exist in base workspace
                if ~evalin('base', 'exist(''ts_rx'', ''var'')')
                    error('Variable ''ts_rx'' not found in workspace');
                end
                if ~evalin('base', 'exist(''ts_ry'', ''var'')')
                    error('Variable ''ts_ry'' not found in workspace');
                end
                if ~evalin('base', 'exist(''ts_z'', ''var'')')
                    error('Variable ''ts_z'' not found in workspace');
                end

                % Load timeseries from workspace
                ts_rx = evalin('base', 'ts_rx');
                ts_ry = evalin('base', 'ts_ry');
                ts_z = evalin('base', 'ts_z');

                % Validate that they are timeseries objects
                if ~isa(ts_rx, 'timeseries')
                    error('ts_rx must be a timeseries object');
                end
                if ~isa(ts_ry, 'timeseries')
                    error('ts_ry must be a timeseries object');
                end
                if ~isa(ts_z, 'timeseries')
                    error('ts_z must be a timeseries object');
                end

                % Extract and validate data dimensions
                % Remove singleton dimensions and ensure data is 1D
                ts_rx.Data = squeeze(ts_rx.Data);
                ts_ry.Data = squeeze(ts_ry.Data);
                ts_z.Data = squeeze(ts_z.Data);

                % Check if still multi-dimensional after squeeze
                if ndims(ts_rx.Data) > 2 || (ismatrix(ts_rx.Data) && size(ts_rx.Data, 2) > 1)
                    warning('ts_rx has multi-column data. Using first column only.');
                    ts_rx.Data = ts_rx.Data(:, 1);
                end
                if ndims(ts_ry.Data) > 2 || (ismatrix(ts_ry.Data) && size(ts_ry.Data, 2) > 1)
                    warning('ts_ry has multi-column data. Using first column only.');
                    ts_ry.Data = ts_ry.Data(:, 1);
                end
                if ndims(ts_z.Data) > 2 || (ismatrix(ts_z.Data) && size(ts_z.Data, 2) > 1)
                    warning('ts_z has multi-column data. Using first column only.');
                    ts_z.Data = ts_z.Data(:, 1);
                end

                % Ensure data is a column vector
                ts_rx.Data = ts_rx.Data(:);
                ts_ry.Data = ts_ry.Data(:);
                ts_z.Data = ts_z.Data(:);

                % Validate final dimensions
                if ~isvector(ts_rx.Data) || ~isvector(ts_ry.Data) || ~isvector(ts_z.Data)
                    error('Data must be 1-dimensional vectors after processing.');
                end

                % Extract time vectors
                t_rx = ts_rx.Time;
                t_ry = ts_ry.Time;
                t_z = ts_z.Time;

                % Validate time vectors match
                if ~isequal(t_rx, t_ry) || ~isequal(t_rx, t_z)
                    warning('Time vectors do not match exactly. Using common time base.');
                    % Find common time range
                    tStart = max([t_rx(1), t_ry(1), t_z(1)]);
                    tEnd = min([t_rx(end), t_ry(end), t_z(end)]);

                    % Resample to common time vector
                    dt = min([mean(diff(t_rx)), mean(diff(t_ry)), mean(diff(t_z))]);
                    t_common = (tStart:dt:tEnd)';

                    ts_rx = resample(ts_rx, t_common);
                    ts_ry = resample(ts_ry, t_common);
                    ts_z = resample(ts_z, t_common);
                end

                % Store loaded timeseries
                app.MIMO_LoadedTimeseries = {ts_rx, ts_ry, ts_z};

                % Update info labels
                app.MIMO_RxInfoLabel.Text = sprintf('%d samples', length(ts_rx.Time));
                app.MIMO_RxInfoLabel.FontColor = app.CLR_Green;

                app.MIMO_RyInfoLabel.Text = sprintf('%d samples', length(ts_ry.Time));
                app.MIMO_RyInfoLabel.FontColor = app.CLR_Green;

                app.MIMO_ZInfoLabel.Text = sprintf('%d samples', length(ts_z.Time));
                app.MIMO_ZInfoLabel.FontColor = app.CLR_Green;

                duration = ts_rx.Time(end) - ts_rx.Time(1);
                app.MIMO_DurationLabel.Text = sprintf('%.2f s', duration);
                app.MIMO_DurationLabel.FontColor = app.CLR_Gray;

                % Enable play button
                app.MIMO_PlayDataBtn.Enable = 'on';

                % Plot preview
                ax = app.MIMO_PlaybackPreviewAx;
                cla(ax); hold(ax, 'on');
                plot(ax, ts_rx.Time, ts_rx.Data, 'Color', app.DOF_Colors{2}, 'LineWidth', 1.5, 'DisplayName', 'Rx');
                plot(ax, ts_ry.Time, ts_ry.Data, 'Color', app.DOF_Colors{3}, 'LineWidth', 1.5, 'DisplayName', 'Ry');
                plot(ax, ts_z.Time, ts_z.Data*10, 'Color', app.DOF_Colors{1}, 'LineWidth', 1.5, 'DisplayName', 'Z (×10)');
                legend(ax, 'Location', 'best');
                xlabel(ax, 'Time (s)', 'Color', app.CLR_Gray);
                ylabel(ax, 'Value', 'Color', app.CLR_Gray);
                title(ax, 'Loaded Timeseries Data', 'Color', app.CLR_Gray);
                grid(ax, 'on');
                hold(ax, 'off');

                disp('✓ Timeseries data loaded successfully');
                disp(['  Duration: ' num2str(duration) ' seconds']);
                disp(['  Samples: ' num2str(length(ts_rx.Time))]);

            catch ex
                % Show error
                app.MIMO_RxInfoLabel.Text = 'Error';
                app.MIMO_RxInfoLabel.FontColor = app.CLR_Red;
                app.MIMO_RyInfoLabel.Text = 'Error';
                app.MIMO_RyInfoLabel.FontColor = app.CLR_Red;
                app.MIMO_ZInfoLabel.Text = 'Error';
                app.MIMO_ZInfoLabel.FontColor = app.CLR_Red;
                app.MIMO_PlayDataBtn.Enable = 'off';

                errordlg(['Failed to load timeseries data: ' ex.message], 'Load Error');
                disp(['✗ Load Error: ' ex.message]);
            end
        end

        function playMIMOTimeseries(app)
            % Play back the loaded timeseries data

            if isempty(app.MIMO_LoadedTimeseries)
                errordlg('No timeseries data loaded. Click "Load Workspace Data" first.', 'No Data');
                return;
            end

            try
                % Extract timeseries data
                ts_rx = app.MIMO_LoadedTimeseries{1};
                ts_ry = app.MIMO_LoadedTimeseries{2};
                ts_z = app.MIMO_LoadedTimeseries{3};

                % Convert to arrays
                t = ts_rx.Time;
                rx = ts_rx.Data;
                ry = ts_ry.Data;
                z = ts_z.Data;

                % Use the existing playback function
                app.playbackMIMOTrajectory(t, rx, ry, z);

                disp('✓ Playing loaded timeseries data');

            catch ex
                errordlg(['Playback failed: ' ex.message], 'Playback Error');
                disp(['✗ Playback Error: ' ex.message]);
            end
        end

        %% ===================== CALLBACKS =====================
        function onModeTabChanged(app)
            if app.ModeTabGroup.SelectedTab == app.MIMO_Tab
                app.updateMIMO();
            else
                app.updateSISO();
            end
        end

        function onSISOPlotTabChanged(app)
            app.updateSISO();
        end

        function onPlantModelChanged(app)
            m = app.SISO_PlantModel.Value;
            isGen = strcmp(m,'Generic');
            isMSD = strcmp(m,'Mass-Spring-Damper');
            isRL  = strcmp(m,'RL Circuit');
            isRLC = strcmp(m,'RLC Circuit');
            is1st = isGen && strcmp(app.SISO_PlantOrd.Value,'1st');

            setVis = @(handles, vis) cellfun(@(h) set(h,'Visible',vis), handles);
            app.SISO_RowOrd.Visible  = tf2onoff(isGen);
            app.SISO_PlantOrd.Visible= tf2onoff(isGen);
            app.SISO_RowK.Visible    = tf2onoff(isGen);
            app.SISO_K.Visible       = tf2onoff(isGen);
            app.SISO_RowTau.Visible  = tf2onoff(is1st);
            app.SISO_Tau.Visible     = tf2onoff(is1st);
            app.SISO_RowWn.Visible   = tf2onoff(isGen && ~is1st);
            app.SISO_Wn.Visible      = tf2onoff(isGen && ~is1st);
            app.SISO_RowZeta.Visible = tf2onoff(isGen && ~is1st);
            app.SISO_Zeta.Visible    = tf2onoff(isGen && ~is1st);
            app.SISO_RowM.Visible    = tf2onoff(isMSD);
            app.SISO_Mass.Visible    = tf2onoff(isMSD);
            app.SISO_RowDamp.Visible = tf2onoff(isMSD);
            app.SISO_Cdamp.Visible   = tf2onoff(isMSD);
            app.SISO_RowSpK.Visible  = tf2onoff(isMSD);
            app.SISO_SpK.Visible     = tf2onoff(isMSD);
            app.SISO_RowR.Visible    = tf2onoff(isRL || isRLC);
            app.SISO_R.Visible       = tf2onoff(isRL || isRLC);
            app.SISO_RowL.Visible    = tf2onoff(isRL || isRLC);
            app.SISO_L.Visible       = tf2onoff(isRL || isRLC);
            app.SISO_RowCap.Visible  = tf2onoff(isRLC);
            app.SISO_Cap.Visible     = tf2onoff(isRLC);
            app.updateSISO();
        end

        function onPIDToggle(app)
            if app.SISO_PIDOn.Value
                app.SISO_LoopMode.Value = 'Closed Loop';
            else
                app.SISO_LoopMode.Value = 'Open Loop';
            end
            app.onSISOSignalChanged();
            app.updateSISO();
        end

        function onSISOSignalChanged(app)
            sig = app.SISO_SigType.Value;
            hasFreq = ismember(sig, {'Sine','Square','Sawtooth'});
            app.SISO_SigFreqRow.Visible = tf2onoff(hasFreq);
            app.SISO_SigFreq.Visible = tf2onoff(hasFreq);
            app.SISO_SigDelayRow.Visible = tf2onoff(~hasFreq);
            app.SISO_SigDelay.Visible = tf2onoff(~hasFreq);
            app.SISO_SigDutyRow.Visible = tf2onoff(strcmp(sig,'Square'));
            app.SISO_SigDuty.Visible = tf2onoff(strcmp(sig,'Square'));

            isCL = strcmp(app.SISO_LoopMode.Value, 'Closed Loop');
            isMSD = strcmp(app.SISO_PlantModel.Value, 'Mass-Spring-Damper');
            if isCL
                app.SISO_LblSigType.Text = 'Reference';
                if strcmp(sig,'Ramp')
                    app.SISO_SigAmpLabel.Text = 'Slope';
                else
                    app.SISO_SigAmpLabel.Text = iif(isMSD,'Position (m)','Amplitude');
                end
            else
                app.SISO_LblSigType.Text = 'Force';
                if strcmp(sig,'Ramp')
                    app.SISO_SigAmpLabel.Text = iif(isMSD,'Slope (N/s)','Slope');
                else
                    app.SISO_SigAmpLabel.Text = iif(isMSD,'Force (N)','Amplitude');
                end
            end
            app.updateSISO();
        end

        function onMIMOSignalTypeChanged(app, ch, sigType)
            % Show/hide duty cycle row based on signal type
            % Duty is only relevant for Square waves

            % Check if UI components exist
            if isempty(app.MIMO_SigDutyRow) || length(app.MIMO_SigDutyRow) < ch
                return;
            end
            if isempty(app.MIMO_SigDutyRow{ch}) || ~isvalid(app.MIMO_SigDutyRow{ch})
                return;
            end

            % Show duty row only for Square wave
            isSquare = strcmp(sigType, 'Square');
            app.MIMO_SigDutyRow{ch}.Visible = tf2onoff(isSquare);

            % Also hide/show the edit field
            if ~isempty(app.MIMO_SigDuty{ch}) && isvalid(app.MIMO_SigDuty{ch})
                app.MIMO_SigDuty{ch}.Visible = tf2onoff(isSquare);
            end

            % Update the simulation
            app.updateMIMO();
        end

        function onFilterTypeChanged(app, idx)
            typeStr = app.SISO_FiltType{idx}.Value;
            ti = find(strcmp(app.FILT_TYPES, typeStr), 1);
            if isempty(ti), ti = 1; end
            app.SISO_FiltL1{idx}.Text = app.FILT_P1_LABELS{ti};
            app.SISO_FiltL2{idx}.Text = app.FILT_P2_LABELS{ti};
            app.SISO_FiltP1{idx}.Value = app.FILT_P1_DEFS(ti);
            app.SISO_FiltP2{idx}.Value = app.FILT_P2_DEFS(ti);
            app.updateSISO();
        end

        %% ===================== DATA READERS =====================
        function [num, den] = getPlantTF(app)
            model = app.SISO_PlantModel.Value;
            switch model
                case 'Mass-Spring-Damper'
                    m = max(app.SISO_Mass.Value, 1e-6);
                    c = max(app.SISO_Cdamp.Value, 0);
                    k = max(app.SISO_SpK.Value, 1e-6);
                    num = [1]; den = [k, c, m];
                case 'RL Circuit'
                    R = max(app.SISO_R.Value, 1e-6);
                    L = max(app.SISO_L.Value, 1e-6);
                    num = [1]; den = [R, L];
                case 'RLC Circuit'
                    R = max(app.SISO_R.Value, 1e-6);
                    L = max(app.SISO_L.Value, 1e-6);
                    C = max(app.SISO_Cap.Value, 1e-12);
                    num = [1]; den = [1, R*C, L*C];
                otherwise % Generic
                    K = app.SISO_K.Value;
                    if strcmp(app.SISO_PlantOrd.Value, '1st')
                        tau = max(app.SISO_Tau.Value, 1e-6);
                        num = [K]; den = [1, tau];
                    else
                        wn = max(app.SISO_Wn.Value, 1e-6);
                        z = app.SISO_Zeta.Value;
                        num = [K*wn^2]; den = [wn^2, 2*z*wn, 1];
                    end
            end
        end

        function [num, den] = getPIDTF(app)
            if ~app.SISO_PIDOn.Value
                num = [1]; den = [1]; return;
            end
            Kp = app.SISO_Kp.Value;
            fi = app.SISO_fi.Value;
            fd = app.SISO_fd.Value;
            Tf = max(app.SISO_Tf.Value, 1e-6);
            wi = 2*pi*fi; wd = 2*pi*fd;
            Ki = Kp * wi;
            Kd = 0; if wd > 1e-15, Kd = Kp / wd; end
            if abs(Ki) < 1e-15 && abs(Kd) < 1e-15
                num = [max(Kp, 1e-10)]; den = [1];
            elseif abs(Ki) < 1e-15
                num = [Kp, Kp*Tf+Kd]; den = [1, Tf];
            else
                num = [Ki, Kp+Ki*Tf, Kp*Tf+Kd]; den = [0, 1, Tf];
            end
        end

        function [num, den] = getFilterTF(app, idx)
            if ~app.SISO_FiltOn{idx}.Value
                num = [1]; den = [1]; return;
            end
            typeStr = app.SISO_FiltType{idx}.Value;
            ti = find(strcmp(app.FILT_TYPES, typeStr), 1);
            typeID = app.FILT_TYPE_IDS{ti};
            p1 = max(app.SISO_FiltP1{idx}.Value, 1e-6);
            p2 = app.SISO_FiltP2{idx}.Value;
            switch typeID
                case 'lowpass'
                    num = [p1^2]; den = [p1^2, 2*p2*p1, 1];
                case 'highpass'
                    num = [0, 0, 1]; den = [p1^2, 2*p2*p1, 1];
                case 'bandpass'
                    num = [0, 2*p2*p1]; den = [p1^2, 2*p2*p1, 1];
                case 'notch'
                    num = [p1^2, 0, 1]; den = [p1^2, 2*p2*p1, 1];
                case 'leadlag'
                    num = [1, 1/p1]; den = [1, 1/max(p2,1e-6)];
                otherwise
                    num = [1]; den = [1];
            end
        end

        function uFn = buildSISOInputFn(app)
            sig = app.SISO_SigType.Value;
            amp = app.SISO_SigAmp.Value;
            freq = max(app.SISO_SigFreq.Value, 1e-6);
            td = app.SISO_SigDelay.Value;
            duty = app.SISO_SigDuty.Value / 100;
            switch sig
                case 'Step',     uFn = @(t) amp*(t>=td);
                case 'Ramp',     uFn = @(t) amp*max(t-td,0);
                case 'Sine',     uFn = @(t) amp*sin(2*pi*freq*t);
                case 'Square',   uFn = @(t) amp*(2*(mod(freq*t,1)<duty)-1);
                case 'Sawtooth', uFn = @(t) amp*(2*mod(freq*t,1)-1);
                otherwise,       uFn = @(t) 0;
            end
        end

        function x0 = parseSISOx0(app)
            s = strtrim(app.SISO_X0.Value);
            if isempty(s) || strcmp(s,'0')
                x0 = []; return;
            end
            vals = str2double(strsplit(s,','));
            x0 = vals(isfinite(vals));
        end

        function label = getLoopLabel(app)
            if strcmp(app.SISO_LoopMode.Value, 'Closed Loop')
                label = 'Closed Loop';
            else
                label = 'Open Loop';
            end
        end

        %% ===================== UI HELPERS =====================
        function ef = addNumField(app, grid, row, label, val)
            lbl = uilabel(grid,'Text',label,'FontColor',app.CLR_Gray,'FontSize',11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            ef = uieditfield(grid,'numeric','Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateSISO());
            ef.Layout.Row = row; ef.Layout.Column = 2;
        end

        function ef = addNumFieldRaw(app, grid, row, val)
            ef = uieditfield(grid,'numeric','Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateSISO());
            ef.Layout.Row = row; ef.Layout.Column = 2;
        end

        function dd = addDropdown(app, grid, row, label, items, val)
            lbl = uilabel(grid,'Text',label,'FontColor',app.CLR_Gray,'FontSize',11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            dd = uidropdown(grid,'Items',items,'Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateSISO());
            dd.Layout.Row = row; dd.Layout.Column = 2;
        end

        function [lbl, ef] = addNFRow(app, grid, row, label, val)
            lbl = uilabel(grid,'Text',label,'FontColor',app.CLR_Gray,'FontSize',11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            ef = uieditfield(grid,'numeric','Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateSISO());
            ef.Layout.Row = row; ef.Layout.Column = 2;
        end

        function [lbl, dd] = addDDRow(app, grid, row, label, items, val)
            lbl = uilabel(grid,'Text',label,'FontColor',app.CLR_Gray,'FontSize',11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            dd = uidropdown(grid,'Items',items,'Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.onPlantModelChanged());
            dd.Layout.Row = row; dd.Layout.Column = 2;
        end

        function [lbl, ef] = addToggleRow(app, grid, row, label, val)
            lbl = uilabel(grid,'Text',label,'FontColor',app.CLR_Gray,'FontSize',11);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            ef = uieditfield(grid,'numeric','Value',val,'FontSize',11,...
                'ValueChangedFcn',@(~,~) app.updateSISO());
            ef.Layout.Row = row; ef.Layout.Column = 2;
        end

        function addSectionLabel(app, grid, row, text)
            lbl = matlab.ui.control.Label('Parent', grid, 'Text', text, ...
                'FontColor', [0.5 0.5 0.55], 'FontSize', 10, 'FontWeight', 'bold');
            lbl.Layout.Row = row; lbl.Layout.Column = [1 2];
        end

        function addSectionLabel2(app, grid, row, text)
            lbl = uilabel(grid,'Text',text,'FontColor',[0.5 0.5 0.55],...
                'FontSize',10,'FontWeight','bold');
            lbl.Layout.Row = row; lbl.Layout.Column = [1 4];
        end

        function styleAxes(app, ax, xlab, ylab)
            ax.Color = app.CLR_BG1;
            ax.XColor = [0.4 0.4 0.42];
            ax.YColor = [0.4 0.4 0.42];
            ax.GridColor = app.CLR_Grid;
            ax.XGrid = 'on'; ax.YGrid = 'on';
            ax.Box = 'on';
            xlabel(ax, xlab, 'Color', app.CLR_Gray);
            ylabel(ax, ylab, 'Color', app.CLR_Gray);
            ax.FontSize = 10;
            ax.FontName = 'Courier New';
        end

        function styleMSDAx(app, ax)
            ax.Color = app.CLR_BG1;
            ax.XColor = 'none';
            ax.YColor = 'none';
            ax.Box = 'off';
            ax.XGrid = 'off'; ax.YGrid = 'off';
        end
    end

    %% STATIC MATH METHODS 
    methods (Static)
        % Polynomial multiplication (ascending order: [a0, a1, a2, ...])
        function r = polyMul(p, q)
            np = length(p); nq = length(q);
            r = zeros(1, np+nq-1);
            for i = 1:np
                for j = 1:nq
                    r(i+j-1) = r(i+j-1) + p(i)*q(j);
                end
            end
        end

        % Polynomial addition (ascending order)
        function r = polyAdd(p, q)
            n = max(length(p), length(q));
            r = zeros(1, n);
            r(1:length(p)) = r(1:length(p)) + p;
            r(1:length(q)) = r(1:length(q)) + q;
        end

        % Complex polynomial evaluation (ascending order)
        function r = polyEvalCx(p, s)
            r = complex(0, 0);
            for i = length(p):-1:1
                r = r * s + p(i);
            end
        end

        % Trim trailing near-zero coefficients
        function p = polyTrim(p)
            while length(p) > 1 && abs(p(end)) < 1e-15
                p(end) = [];
            end
        end

        % Build open-loop and closed-loop system
        function sys = buildSystemTF(gn, gd, cn, cd, filts)
            oN = ControlTunerApp.polyMul(cn, gn);
            oD = ControlTunerApp.polyMul(cd, gd);
            for i = 1:length(filts)
                oN = ControlTunerApp.polyMul(oN, filts{i}.num);
                oD = ControlTunerApp.polyMul(oD, filts{i}.den);
            end
            sys.ol.n = ControlTunerApp.polyTrim(oN);
            sys.ol.d = ControlTunerApp.polyTrim(oD);
            sys.cl.n = ControlTunerApp.polyTrim(oN);
            sys.cl.d = ControlTunerApp.polyTrim(ControlTunerApp.polyAdd(oD, oN));
        end

        % Frequency response
        function [mag, phase] = freqResponse(num, den, freqs)
            nf = length(freqs);
            mag = zeros(1, nf);
            phase = zeros(1, nf);
            for i = 1:nf
                jw = complex(0, freqs(i));
                H = ControlTunerApp.polyEvalCx(num, jw) / ...
                    ControlTunerApp.polyEvalCx(den, jw);
                mag(i) = 20*log10(max(abs(H), 1e-30));
                phase(i) = angle(H) * 180/pi;
            end
            % Unwrap phase
            for i = 2:nf
                while phase(i) - phase(i-1) > 180, phase(i) = phase(i)-360; end
                while phase(i) - phase(i-1) < -180, phase(i) = phase(i)+360; end
            end
        end

        % Transfer function to state-space (controllable canonical form)
        function ss = tf2ss_manual(num, den)
            den = ControlTunerApp.polyTrim(den);
            n = length(den) - 1;
            if n == 0
                ss.A = []; ss.B = []; ss.C = []; ss.n = 0;
                ss.D = num(1) / (den(1) + 1e-30);
                return;
            end
            an = den(end);
            den = den / an;
            num_pad = zeros(1, n+1);
            num_pad(1:min(length(num),n+1)) = num(1:min(length(num),n+1));
            num_pad = num_pad / an;
            D = num_pad(n+1);
            A = zeros(n);
            for i = 1:n-1, A(i,i+1) = 1; end
            for i = 1:n, A(n,i) = -den(i); end
            B = zeros(n,1); B(n) = 1;
            C = zeros(1,n);
            for i = 1:n, C(i) = num_pad(i) - D*den(i); end
            ss.A = A; ss.B = B; ss.C = C; ss.D = D; ss.n = n;
        end

        % Custom signal RK4 simulation
        function [t, y, u_out, unstable] = simCustom_calc(ss, uFn, tEnd, nPts, x0)
            if ss.n == 0
                t = linspace(0, tEnd, nPts);
                u_out = arrayfun(uFn, t);
                y = ss.D * u_out;
                unstable = false;
                return;
            end
            dt = tEnd / (nPts-1);
            x = zeros(ss.n, 1);
            if ~isempty(x0)
                for i = 1:min(length(x0), ss.n), x(i) = x0(i); end
            end
            t = zeros(1,nPts); y = zeros(1,nPts); u_out = zeros(1,nPts);
            unstable = false;
            A = ss.A; B = ss.B; Cv = ss.C; D = ss.D;

            for k = 1:nPts
                tc = (k-1)*dt; u = uFn(tc);
                t(k) = tc; u_out(k) = u;
                y(k) = Cv*x + D*u;
                if abs(y(k)) > 1e8
                    unstable = true;
                    for j = k+1:nPts
                        t(j)=(j-1)*dt; u_out(j)=uFn((j-1)*dt); y(j)=NaN;
                    end
                    return;
                end
                um = uFn(tc+dt/2); ue = uFn(tc+dt);
                k1 = A*x + B*u;
                k2 = A*(x+dt/2*k1) + B*um;
                k3 = A*(x+dt/2*k2) + B*um;
                k4 = A*(x+dt*k3) + B*ue;
                x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
            end
        end

        % Bode metrics calculation
        function bm = bodeMetrics_calc(freqs, mag, phase)
            bm.gcf = NaN; bm.pm = NaN; bm.pcf = NaN; bm.gm = NaN;
            for i = 2:length(mag)
                if isnan(bm.gcf)
                    if (mag(i-1)>=0 && mag(i)<0) || (mag(i-1)<0 && mag(i)>=0)
                        t_interp = (0-mag(i-1))/(mag(i)-mag(i-1));
                        bm.gcf = freqs(i-1)*(freqs(i)/freqs(i-1))^t_interp;
                        bm.pm = 180 + (phase(i-1)+t_interp*(phase(i)-phase(i-1)));
                    end
                end
            end
            for i = 2:length(phase)
                if isnan(bm.pcf)
                    if (phase(i-1)>=-180 && phase(i)<-180) || (phase(i-1)<-180 && phase(i)>=-180)
                        t_interp = (-180-phase(i-1))/(phase(i)-phase(i-1));
                        bm.pcf = freqs(i-1)*(freqs(i)/freqs(i-1))^t_interp;
                        bm.gm = -(mag(i-1)+t_interp*(mag(i)-mag(i-1)));
                    end
                end
            end
        end

    end
end

%%  UTILITY FUNCTIONS 
function s = tf2onoff(val)
    if val, s = 'on'; else, s = 'off'; end
end

function r = iif(cond, a, b)
    if cond, r = a; else, r = b; end
end
