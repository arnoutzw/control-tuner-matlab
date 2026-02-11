classdef ControlTunerApp < handle
% ControlTunerApp - Interactive PID Control Loop Tuner (SISO + MIMO)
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
        SISO_Tend;  SISO_Fmin;  SISO_Fmax
        % Time Simulator
        SISO_LoopMode;  SISO_SigType;  SISO_SigAmp
        SISO_SigFreq;   SISO_SigDelay;  SISO_SigDuty
        SISO_SigOff;    SISO_X0;        SISO_SigAmpLabel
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
        SISO_MagAx; SISO_PhaseAx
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
        MIMO_Tend; MIMO_Fmin; MIMO_Fmax
        MIMO_SigType; MIMO_SigAmp; MIMO_SigFreq
        MIMO_SigDelay; MIMO_SigDuty; MIMO_SigOff; MIMO_X0
        MIMO_SigFreqRow; MIMO_SigDelayRow; MIMO_SigDutyRow
        MIMO_Example; MIMO_N; MIMO_M_dim; MIMO_P
        MIMO_TableA; MIMO_TableB; MIMO_TableC; MIMO_TableD
        MIMO_DimsLabel; MIMO_MatPanel
        MIMO_PIDPanel; MIMO_PIDOn; MIMO_PIDKp; MIMO_PIDFi
        MIMO_PIDFd; MIMO_PIDTf; MIMO_NDoF_current
        MIMO_ExcCh; MIMO_ExcAmp
        MIMO_PlotTabs
        MIMO_StepAx; MIMO_ImpulseAx; MIMO_MagAx; MIMO_PhaseAx; MIMO_SimAx
        MIMO_MetricsLabel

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
            app.DarkMode = true;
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

            app.MIMO_PIDOn = {}; app.MIMO_PIDKp = {};
            app.MIMO_PIDFi = {}; app.MIMO_PIDFd = {};
            app.MIMO_PIDTf = {}; app.MIMO_NDoF_current = 0;
            app.AnimSpeed = 1; app.AnimPaused = false;

            app.createUI();
            app.onPlantModelChanged();
            app.onSISOSignalChanged();
            app.updateSISO();
            app.loadMIMOExample();
        end

        function delete(app)
            if ~isempty(app.AnimTimer) && isvalid(app.AnimTimer)
                stop(app.AnimTimer); delete(app.AnimTimer);
            end
            if isvalid(app.Fig), delete(app.Fig); end
        end
    end

    %% ===================== THEME =====================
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
            if app.ModeTabGroup.SelectedTab == app.MIMO_Tab
                app.updateMIMO();
            else
                app.updateSISO();
            end
        end

        function applyTheme(app, oldBG0, oldBG1, oldBG2, oldGray)
            % Figure
            app.Fig.Color = app.CLR_BG0;

            % Tab backgrounds
            app.SISO_Tab.BackgroundColor = app.CLR_BG0;
            app.MIMO_Tab.BackgroundColor = app.CLR_BG0;

            % Re-style all axes
            allAxes = {app.SISO_MagAx, app.SISO_PhaseAx, app.SISO_TimePlotAx, ...
                       app.MIMO_StepAx, app.MIMO_ImpulseAx, app.MIMO_MagAx, ...
                       app.MIMO_PhaseAx, app.MIMO_SimAx};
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

    %% ===================== UI CREATION =====================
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
            app.MIMO_Tab = uitab(app.ModeTabGroup,'Title','MIMO',...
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
            app.SISO_Fmin = app.addNumField(sg, 3, 'f_min (Hz)', 0.001);
            app.SISO_Fmax = app.addNumField(sg, 4, 'f_max (Hz)', 200);
            app.addSectionLabel(sg, 6, 'TIME SIMULATOR');
            app.SISO_LoopMode = app.addDropdown(sg, 7, 'Mode', {'Open Loop','Closed Loop'}, 'Open Loop');
            app.SISO_LblSigType = uilabel(sg,'Text','Force','FontColor',app.CLR_Gray,'FontSize',11);
            app.SISO_LblSigType.Layout.Row = 8; app.SISO_LblSigType.Layout.Column = 1;
            app.SISO_SigType = uidropdown(sg,'Items',{'Step','Ramp','Sine','Square','Sawtooth'},...
                'Value','Step','FontSize',11,'ValueChangedFcn',@(~,~) app.onSISOSignalChanged());
            app.SISO_SigType.Layout.Row = 8; app.SISO_SigType.Layout.Column = 2;
            app.SISO_SigAmpLabel = uilabel(sg,'Text','Amplitude','FontColor',app.CLR_Gray,'FontSize',11);
            app.SISO_SigAmpLabel.Layout.Row = 9; app.SISO_SigAmpLabel.Layout.Column = 1;
            app.SISO_SigAmp = app.addNumFieldRaw(sg, 9, 1);
            [app.SISO_SigFreqRow, app.SISO_SigFreq] = app.addToggleRow(sg, 10, 'Freq (Hz)', 1);
            [app.SISO_SigDelayRow, app.SISO_SigDelay] = app.addToggleRow(sg, 11, 'Delay (s)', 0);
            [app.SISO_SigDutyRow, app.SISO_SigDuty] = app.addToggleRow(sg, 12, 'Duty (%)', 50);
            app.SISO_SigOff = app.addNumField(sg, 13, 'Offset', 0);
            lx0 = uilabel(sg,'Text','x_0','FontColor',app.CLR_Gray,'FontSize',11);
            lx0.Layout.Row=14; lx0.Layout.Column=1;
            app.SISO_X0 = uieditfield(sg,'text','Value','0','FontSize',11);
            app.SISO_X0.Layout.Row=14; app.SISO_X0.Layout.Column=2;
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
                app.SISO_FiltOn{i} = uicheckbox(fg,'Text','','Value',i==1,...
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
            bg = uigridlayout(bodeTab,[2 1],'Padding',2,'RowSpacing',4);
            app.SISO_MagAx = uiaxes(bg);
            app.SISO_PhaseAx = uiaxes(bg);
            app.styleAxes(app.SISO_MagAx, 'Frequency (Hz)', 'Magnitude (dB)');
            app.styleAxes(app.SISO_PhaseAx, 'Frequency (Hz)', 'Phase (deg)');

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

        %% ---------- MIMO UI ----------
        function createMIMOUI(app)
            gl = uigridlayout(app.MIMO_Tab,[1 2],'ColumnWidth',{320,'1x'},...
                'Padding',2,'ColumnSpacing',4);

            % --- Sidebar ---
            sidePanel = uipanel(gl,'BackgroundColor',app.CLR_BG1,'BorderType','none');
            sideGL = uigridlayout(sidePanel,[1 1],'Padding',2);
            app.MIMO_SidebarTabs = uitabgroup(sideGL);

            % Tab: Simulation
            simTab = uitab(app.MIMO_SidebarTabs,'Title','Sim','BackgroundColor',app.CLR_BG1);
            sg = uigridlayout(simTab,[18 2],'ColumnWidth',{90,'1x'},...
                'RowHeight',repmat({25},1,18),'Padding',[6 6 6 6],'RowSpacing',3);
            app.addSectionLabel(sg, 1, 'SIMULATION');
            app.MIMO_Tend = app.addNumField(sg, 2, 'T_end (s)', 10);
            app.MIMO_Fmin = app.addNumField(sg, 3, 'f_min (Hz)', 0.001);
            app.MIMO_Fmax = app.addNumField(sg, 4, 'f_max (Hz)', 200);
            app.addSectionLabel(sg, 6, 'SIGNAL');
            app.MIMO_SigType = app.addDropdown(sg, 7, 'Type', ...
                {'Step','Ramp','Sine','Square','Sawtooth'}, 'Step');
            app.MIMO_SigType.ValueChangedFcn = @(~,~) app.onMIMOSignalChanged();
            app.MIMO_SigAmp = app.addNumField(sg, 8, 'Amplitude', 1);
            [app.MIMO_SigFreqRow, app.MIMO_SigFreq]   = app.addToggleRow(sg, 9, 'Freq (Hz)', 1);
            [app.MIMO_SigDelayRow, app.MIMO_SigDelay]  = app.addToggleRow(sg, 10, 'Delay (s)', 0);
            [app.MIMO_SigDutyRow, app.MIMO_SigDuty]    = app.addToggleRow(sg, 11, 'Duty (%)', 50);
            app.MIMO_SigOff = app.addNumField(sg, 12, 'Offset', 0);
            lx0 = uilabel(sg,'Text','x_0','FontColor',app.CLR_Gray,'FontSize',11);
            lx0.Layout.Row=13; lx0.Layout.Column=1;
            app.MIMO_X0 = uieditfield(sg,'text','Value','0','FontSize',11);
            app.MIMO_X0.Layout.Row=13; app.MIMO_X0.Layout.Column=2;
            app.MIMO_X0.ValueChangedFcn = @(~,~) app.updateMIMO();
            app.addSectionLabel(sg, 15, 'EXCITATION');
            app.MIMO_ExcCh = app.addDropdown(sg, 16, 'Channel', {'Ch 1','Ch 2'}, 'Ch 1');
            app.MIMO_ExcAmp = app.addNumField(sg, 17, 'Amplitude', 1);

            % Tab: State-Space
            ssTab = uitab(app.MIMO_SidebarTabs,'Title','State Space','BackgroundColor',app.CLR_BG1);
            ssG = uigridlayout(ssTab,[10 1],'RowHeight',{25,30,25,25,'1x','1x','1x','1x',20,25},...
                'Padding',[6 6 6 6],'RowSpacing',3);
            app.addSectionLabel2(ssG, 1, 'STATE-SPACE PLANT');

            dimG = uigridlayout(ssG,[1 8],'ColumnWidth',{15,40,15,40,15,40,'1x',90},...
                'Padding',0);
            dimG.Layout.Row = 2;
            uilabel(dimG,'Text','n','FontColor',app.CLR_Gray,'FontSize',11,'FontWeight','bold');
            app.MIMO_N = uidropdown(dimG,'Items',{'1','2','3'},'Value','2','FontSize',11,...
                'ValueChangedFcn',@(~,~) app.onMIMODimsChanged());
            uilabel(dimG,'Text','m','FontColor',app.CLR_Gray,'FontSize',11,'FontWeight','bold');
            app.MIMO_M_dim = uidropdown(dimG,'Items',{'1','2','3'},'Value','2','FontSize',11,...
                'ValueChangedFcn',@(~,~) app.onMIMODimsChanged());
            uilabel(dimG,'Text','p','FontColor',app.CLR_Gray,'FontSize',11,'FontWeight','bold');
            app.MIMO_P = uidropdown(dimG,'Items',{'1','2','3'},'Value','2','FontSize',11,...
                'ValueChangedFcn',@(~,~) app.onMIMODimsChanged());

            exL = uilabel(ssG,'Text','Example:','FontColor',app.CLR_Gray,'FontSize',11);
            exL.Layout.Row = 3;
            app.MIMO_Example = uidropdown(ssG,'Items',...
                {'-- Custom --','2-DoF 1st Order','SISO 2nd Order','3-DoF 1st Order'},...
                'Value','2-DoF 1st Order','FontSize',11,...
                'ValueChangedFcn',@(~,~) app.loadMIMOExample());
            app.MIMO_Example.Layout.Row = 4;

            % Matrix tables
            matLabels = {'A','B','C','D'};
            tables = cell(1,4);
            for i = 1:4
                p = uipanel(ssG,'Title',matLabels{i},'BackgroundColor',app.CLR_BG2,...
                    'ForegroundColor',app.CLR_Gray,'FontSize',11);
                p.Layout.Row = 4+i;
                tbl = uitable(p,'Data',zeros(2),'ColumnEditable',true,...
                    'FontSize',10,'RowName',{},'ColumnName',{},...
                    'CellEditCallback',@(~,~) app.onMIMOMatChanged());
                tbl.Position = [2 2 p.Position(3)-4 p.Position(4)-20];
                tables{i} = tbl;
            end
            app.MIMO_TableA = tables{1}; app.MIMO_TableB = tables{2};
            app.MIMO_TableC = tables{3}; app.MIMO_TableD = tables{4};

            app.MIMO_DimsLabel = uilabel(ssG,'Text','n=2 m=2 p=2 DoF=2',...
                'FontColor',app.CLR_Gray,'FontSize',10,'FontName','Courier New');
            app.MIMO_DimsLabel.Layout.Row = 9;

            % Tab: PID
            pidTab = uitab(app.MIMO_SidebarTabs,'Title','PID','BackgroundColor',app.CLR_BG1);
            app.MIMO_PIDPanel = uipanel(pidTab,'BackgroundColor',app.CLR_BG1,...
                'BorderType','none','Position',[0 0 300 400]);

            % --- Plot Area ---
            plotPanel = uipanel(gl,'BackgroundColor',app.CLR_BG0,'BorderType','none');
            ppGL = uigridlayout(plotPanel,[3 1],'RowHeight',{22,22,'1x'},...
                'Padding',[4 4 4 4],'RowSpacing',4);
            app.MIMO_MetricsLabel = uilabel(ppGL,'Text','',...
                'FontColor',app.CLR_Gray,'FontSize',11,...
                'FontName','Courier New','Interpreter','tex');
            app.MIMO_MetricsLabel.Layout.Row = 1;

            app.MIMO_PlotTabs = uitabgroup(ppGL);
            app.MIMO_PlotTabs.Layout.Row = 3;
            app.MIMO_PlotTabs.SelectionChangedFcn = @(~,~) app.updateMIMO();

            stepT = uitab(app.MIMO_PlotTabs,'Title','Step','BackgroundColor',app.CLR_BG0);
            ag = uigridlayout(stepT,[1 1],'Padding',2);
            app.MIMO_StepAx = uiaxes(ag);
            app.styleAxes(app.MIMO_StepAx,'Time (s)','Amplitude');

            impT = uitab(app.MIMO_PlotTabs,'Title','Impulse','BackgroundColor',app.CLR_BG0);
            ag2 = uigridlayout(impT,[1 1],'Padding',2);
            app.MIMO_ImpulseAx = uiaxes(ag2);
            app.styleAxes(app.MIMO_ImpulseAx,'Time (s)','Amplitude');

            bodeT = uitab(app.MIMO_PlotTabs,'Title','Bode','BackgroundColor',app.CLR_BG0);
            bg2 = uigridlayout(bodeT,[2 1],'Padding',2,'RowSpacing',4);
            app.MIMO_MagAx = uiaxes(bg2);
            app.MIMO_PhaseAx = uiaxes(bg2);
            app.styleAxes(app.MIMO_MagAx,'Frequency (Hz)','Magnitude (dB)');
            app.styleAxes(app.MIMO_PhaseAx,'Frequency (Hz)','Phase (deg)');

            simT = uitab(app.MIMO_PlotTabs,'Title','Simulator','BackgroundColor',app.CLR_BG0);
            ag3 = uigridlayout(simT,[1 1],'Padding',2);
            app.MIMO_SimAx = uiaxes(ag3);
            app.styleAxes(app.MIMO_SimAx,'Time (s)','Amplitude');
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
                fMin = max(app.SISO_Fmin.Value, 1e-6);
                fMax = max(app.SISO_Fmax.Value, fMin*10);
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

        %% ===================== MIMO UPDATE =====================
        function updateMIMO(app)
            try
                ss_data = app.readMIMOSS();
                if isempty(ss_data), return; end
                pids = app.readMIMOPIDs(ss_data.nDoF);

                tEnd = max(app.MIMO_Tend.Value, 0.1);
                fMin = max(app.MIMO_Fmin.Value, 1e-6);
                fMax = max(app.MIMO_Fmax.Value, fMin*10);
                nPts = 2000; nFreq = 500;

                excChStr = app.MIMO_ExcCh.Value;
                excCh = str2double(regexp(excChStr,'\d+','match','once'));
                if isnan(excCh) || excCh < 1, excCh = 1; end
                excCh = min(excCh, ss_data.nDoF);
                excAmp = app.MIMO_ExcAmp.Value;
                dt = tEnd / (nPts - 1);

                % Frequency array
                freqs = logspace(log10(fMin*2*pi), log10(fMax*2*pi), nFreq);
                fHz = freqs / (2*pi);

                % Frequency response
                frAll = ControlTunerApp.mimoFreqResp_calc(ss_data, pids, freqs);
                bmAll = cell(ss_data.nDoF, 1);
                for ch = 1:ss_data.nDoF
                    bmAll{ch} = ControlTunerApp.bodeMetrics_calc(freqs, frAll{ch}.m, frAll{ch}.ph);
                end

                % Step response
                stepRef = @(ch, t) (ch == excCh) * excAmp * (t >= 0);
                stepData = ControlTunerApp.mimoTimeSim_calc(ss_data, pids, tEnd, nPts, stepRef, []);

                % Impulse response
                impAmp = excAmp / dt;
                impRef = @(ch, t) (ch == excCh) * impAmp * (t < dt*1.5);
                impData = ControlTunerApp.mimoTimeSim_calc(ss_data, pids, tEnd, nPts, impRef, []);

                % Custom sim
                uFn = app.buildMIMOInputFn();
                x0 = app.parseMIMOx0();
                simRef = @(ch, t) (ch == excCh) * uFn(t);
                simData = ControlTunerApp.mimoTimeSim_calc(ss_data, pids, tEnd, nPts, simRef, x0);

                cols = app.DOF_Colors;
                tab = app.MIMO_PlotTabs.SelectedTab;

                % Step plot
                if strcmp(tab.Title, 'Step')
                    ax = app.MIMO_StepAx; cla(ax); hold(ax,'on');
                    plot(ax, stepData.t, ones(size(stepData.t))*excAmp, '--', ...
                        'Color', [app.CLR_Grid 0.5], 'LineWidth', 1);
                    legs = {'Reference'};
                    for ch = 1:ss_data.nDoF
                        plot(ax, stepData.t, stepData.ys(ch,:), '-', ...
                            'Color', cols{mod(ch-1,8)+1}, 'LineWidth', 2);
                        legs{end+1} = sprintf('Ch %d', ch);
                    end
                    hold(ax,'off');
                    legend(ax, legs, 'TextColor', app.CLR_Gray, 'Color', app.CLR_BG2, ...
                        'EdgeColor', app.CLR_Grid, 'FontSize', 9);
                    title(ax, 'Step Response', 'Color', app.CLR_Gray);
                end

                % Impulse plot
                if strcmp(tab.Title, 'Impulse')
                    ax = app.MIMO_ImpulseAx; cla(ax); hold(ax,'on');
                    plot(ax, [0 tEnd], [0 0], '--', 'Color', [app.CLR_Grid 0.5], 'LineWidth', 1);
                    legs = {'Zero'};
                    for ch = 1:ss_data.nDoF
                        plot(ax, impData.t, impData.ys(ch,:), '-', ...
                            'Color', cols{mod(ch-1,8)+1}, 'LineWidth', 2);
                        legs{end+1} = sprintf('Ch %d', ch);
                    end
                    hold(ax,'off');
                    legend(ax, legs, 'TextColor', app.CLR_Gray, 'Color', app.CLR_BG2, ...
                        'EdgeColor', app.CLR_Grid, 'FontSize', 9);
                    title(ax, 'Impulse Response', 'Color', app.CLR_Gray);
                end

                % Bode plots
                if strcmp(tab.Title, 'Bode')
                    ax1 = app.MIMO_MagAx; ax2 = app.MIMO_PhaseAx;
                    cla(ax1); hold(ax1,'on');
                    plot(ax1, [fMin fMax], [0 0], '--', 'Color', app.CLR_Grid, 'LineWidth', 0.5);
                    legs = {};
                    for ch = 1:ss_data.nDoF
                        plot(ax1, fHz, frAll{ch}.m, '-', 'Color', cols{mod(ch-1,8)+1}, 'LineWidth', 2);
                        legs{end+1} = sprintf('L%d', ch);
                    end
                    hold(ax1,'off');
                    ax1.XScale = 'log'; xlim(ax1, [fMin fMax]);
                    legend(ax1, legs, 'TextColor', app.CLR_Gray, 'Color', app.CLR_BG2, ...
                        'EdgeColor', app.CLR_Grid, 'FontSize', 9);
                    title(ax1, 'Magnitude (dB)', 'Color', app.CLR_Gray);

                    cla(ax2); hold(ax2,'on');
                    plot(ax2, [fMin fMax], [-180 -180], '--', 'Color', app.CLR_Grid, 'LineWidth', 0.5);
                    for ch = 1:ss_data.nDoF
                        plot(ax2, fHz, frAll{ch}.ph, '-', 'Color', cols{mod(ch-1,8)+1}, 'LineWidth', 2);
                    end
                    hold(ax2,'off');
                    ax2.XScale = 'log'; xlim(ax2, [fMin fMax]);
                    title(ax2, 'Phase (deg)', 'Color', app.CLR_Gray);
                end

                % Simulator
                if strcmp(tab.Title, 'Simulator')
                    ax = app.MIMO_SimAx; cla(ax); hold(ax,'on');
                    plot(ax, simData.t, simData.rs(excCh,:), '--', ...
                        'Color', [app.CLR_Blue 0.5], 'LineWidth', 1.5);
                    legs = {'Input r(t)'};
                    for ch = 1:ss_data.nDoF
                        plot(ax, simData.t, simData.ys(ch,:), '-', ...
                            'Color', cols{mod(ch-1,8)+1}, 'LineWidth', 2);
                        legs{end+1} = sprintf('y%d(t)', ch);
                    end
                    hold(ax,'off');
                    legend(ax, legs, 'TextColor', app.CLR_Gray, 'Color', app.CLR_BG2, ...
                        'EdgeColor', app.CLR_Grid, 'FontSize', 9);
                    title(ax, 'Simulator', 'Color', app.CLR_Gray);
                end

                % Metrics
                app.updateMIMOMetrics(bmAll, stepData, excCh, excAmp);
            catch ex
                disp(['MIMO Update Error: ' ex.message]);
            end
        end

        function updateMIMOMetrics(app, bmAll, stepData, excCh, excAmp)
            tab = app.MIMO_PlotTabs.SelectedTab;
            str = '';
            if strcmp(tab.Title, 'Bode')
                for ch = 1:length(bmAll)
                    bm = bmAll{ch};
                    gm_s = 'Inf'; pm_s = '--';
                    if ~isnan(bm.gm), gm_s = sprintf('%.1fdB',bm.gm); end
                    if ~isnan(bm.pm), pm_s = sprintf('%.1f°',bm.pm); end
                    str = [str sprintf('Ch%d GM:%s PM:%s  ', ch, gm_s, pm_s)];
                end
            elseif strcmp(tab.Title, 'Step')
                if stepData.unstable
                    str = 'UNSTABLE';
                else
                    ys = stepData.ys(excCh,:);
                    valid = ys(isfinite(ys));
                    if length(valid) > 20
                        tail = valid(end-max(floor(length(valid)*0.1),5)+1:end);
                        fv = mean(tail);
                        pk = max(valid);
                        os = 0; if fv > 0, os = max(0,(pk-fv)/fv*100); end
                        sse = 0; if abs(excAmp) > 1e-10, sse = abs(1-fv/excAmp); end
                        str = sprintf('Ch%d  OS:%.1f%%  SSE:%.4f  Final:%.4f', excCh, os, sse, fv);
                    end
                end
            end
            app.MIMO_MetricsLabel.Text = str;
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

        function onMIMOSignalChanged(app)
            sig = app.MIMO_SigType.Value;
            hasFreq = ismember(sig, {'Sine','Square','Sawtooth'});
            app.MIMO_SigFreqRow.Visible = tf2onoff(hasFreq);
            app.MIMO_SigFreq.Visible = tf2onoff(hasFreq);
            app.MIMO_SigDelayRow.Visible = tf2onoff(~hasFreq);
            app.MIMO_SigDelay.Visible = tf2onoff(~hasFreq);
            app.MIMO_SigDutyRow.Visible = tf2onoff(strcmp(sig,'Square'));
            app.MIMO_SigDuty.Visible = tf2onoff(strcmp(sig,'Square'));
            app.updateMIMO();
        end

        function onMIMODimsChanged(app)
            app.MIMO_Example.Value = '-- Custom --';
            app.rebuildMIMOMatrices();
            app.updateMIMO();
        end

        function onMIMOMatChanged(app)
            app.MIMO_Example.Value = '-- Custom --';
            app.updateMIMO();
        end

        function loadMIMOExample(app)
            ex = app.MIMO_Example.Value;
            switch ex
                case '2-DoF 1st Order'
                    app.MIMO_N.Value='2'; app.MIMO_M_dim.Value='2'; app.MIMO_P.Value='2';
                    app.rebuildMIMOMatrices();
                    app.MIMO_TableA.Data = [-1 0; 0 -2];
                    app.MIMO_TableB.Data = [1 0; 0 1];
                    app.MIMO_TableC.Data = [1 0; 0 1];
                    app.MIMO_TableD.Data = [0 0; 0 0];
                case 'SISO 2nd Order'
                    app.MIMO_N.Value='2'; app.MIMO_M_dim.Value='1'; app.MIMO_P.Value='1';
                    app.rebuildMIMOMatrices();
                    app.MIMO_TableA.Data = [0 1; -4 -1];
                    app.MIMO_TableB.Data = [0; 1];
                    app.MIMO_TableC.Data = [1 0];
                    app.MIMO_TableD.Data = 0;
                case '3-DoF 1st Order'
                    app.MIMO_N.Value='3'; app.MIMO_M_dim.Value='3'; app.MIMO_P.Value='3';
                    app.rebuildMIMOMatrices();
                    app.MIMO_TableA.Data = [-1 0 0; 0 -2 0; 0 0 -5];
                    app.MIMO_TableB.Data = eye(3);
                    app.MIMO_TableC.Data = eye(3);
                    app.MIMO_TableD.Data = zeros(3);
            end
            % Rebuild DoF PID UI
            ss_data = app.readMIMOSS();
            if ~isempty(ss_data)
                app.buildMIMOPIDUI(ss_data.nDoF);
                % Update excitation channel dropdown
                items = cell(1, ss_data.nDoF);
                for i = 1:ss_data.nDoF, items{i} = sprintf('Ch %d', i); end
                app.MIMO_ExcCh.Items = items;
                app.MIMO_ExcCh.Value = items{1};
            end
            app.updateMIMO();
        end

        function rebuildMIMOMatrices(app)
            n = str2double(app.MIMO_N.Value);
            m = str2double(app.MIMO_M_dim.Value);
            p = str2double(app.MIMO_P.Value);
            app.MIMO_TableA.Data = zeros(n);
            app.MIMO_TableB.Data = zeros(n, m);
            app.MIMO_TableC.Data = zeros(p, n);
            app.MIMO_TableD.Data = zeros(p, m);
            app.MIMO_TableA.ColumnEditable = true(1,n);
            app.MIMO_TableB.ColumnEditable = true(1,m);
            app.MIMO_TableC.ColumnEditable = true(1,n);
            app.MIMO_TableD.ColumnEditable = true(1,m);
            nDoF = min(m, p);
            app.buildMIMOPIDUI(nDoF);
            items = cell(1, nDoF);
            for i = 1:nDoF, items{i} = sprintf('Ch %d', i); end
            app.MIMO_ExcCh.Items = items;
            if nDoF > 0, app.MIMO_ExcCh.Value = items{1}; end
            app.MIMO_DimsLabel.Text = sprintf('n=%d m=%d p=%d DoF=%d', n, m, p, nDoF);
        end

        function buildMIMOPIDUI(app, nDoF)
            if nDoF == app.MIMO_NDoF_current, return; end
            % Clear existing
            delete(app.MIMO_PIDPanel.Children);
            app.MIMO_PIDOn = cell(1, nDoF);
            app.MIMO_PIDKp = cell(1, nDoF);
            app.MIMO_PIDFi = cell(1, nDoF);
            app.MIMO_PIDFd = cell(1, nDoF);
            app.MIMO_PIDTf = cell(1, nDoF);
            pg = uigridlayout(app.MIMO_PIDPanel,[nDoF*5+1 2],...
                'ColumnWidth',{90,'1x'},...
                'RowHeight',repmat({22},1,nDoF*5+1),...
                'Padding',[6 6 6 6],'RowSpacing',2);
            app.addSectionLabel(pg, 1, 'PER-DOF PID CONTROLLERS');
            for i = 1:nDoF
                r = 2 + (i-1)*5;
                col = app.DOF_Colors{mod(i-1,8)+1};
                colStr = sprintf('rgb(%d,%d,%d)', round(col*255));
                lbl = uilabel(pg,'Text',sprintf('DoF %d', i),...
                    'FontColor',col,'FontWeight','bold','FontSize',11);
                lbl.Layout.Row = r; lbl.Layout.Column = 1;
                app.MIMO_PIDOn{i} = uicheckbox(pg,'Text','Enabled','Value',true,...
                    'FontColor',app.CLR_Gray,'FontSize',10,...
                    'ValueChangedFcn',@(~,~) app.updateMIMO());
                app.MIMO_PIDOn{i}.Layout.Row = r; app.MIMO_PIDOn{i}.Layout.Column = 2;
                app.MIMO_PIDKp{i} = app.addNumField(pg, r+1, 'Kp', 1);
                app.MIMO_PIDKp{i}.ValueChangedFcn = @(~,~) app.updateMIMO();
                app.MIMO_PIDFi{i} = app.addNumField(pg, r+2, 'fi (Hz)', 0.08);
                app.MIMO_PIDFi{i}.ValueChangedFcn = @(~,~) app.updateMIMO();
                app.MIMO_PIDFd{i} = app.addNumField(pg, r+3, 'fd (Hz)', 0.8);
                app.MIMO_PIDFd{i}.ValueChangedFcn = @(~,~) app.updateMIMO();
                app.MIMO_PIDTf{i} = app.addNumField(pg, r+4, 'Tf (s)', 0.01);
                app.MIMO_PIDTf{i}.ValueChangedFcn = @(~,~) app.updateMIMO();
            end
            app.MIMO_NDoF_current = nDoF;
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
            off = app.SISO_SigOff.Value;
            freq = max(app.SISO_SigFreq.Value, 1e-6);
            td = app.SISO_SigDelay.Value;
            duty = app.SISO_SigDuty.Value / 100;
            switch sig
                case 'Step',     uFn = @(t) off + amp*(t>=td);
                case 'Ramp',     uFn = @(t) off + amp*max(t-td,0);
                case 'Sine',     uFn = @(t) off + amp*sin(2*pi*freq*t);
                case 'Square',   uFn = @(t) off + amp*(2*(mod(freq*t,1)<duty)-1);
                case 'Sawtooth', uFn = @(t) off + amp*(2*mod(freq*t,1)-1);
                otherwise,       uFn = @(t) off;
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

        function ss_data = readMIMOSS(app)
            n = str2double(app.MIMO_N.Value);
            m = str2double(app.MIMO_M_dim.Value);
            p = str2double(app.MIMO_P.Value);
            A = app.MIMO_TableA.Data;
            B = app.MIMO_TableB.Data;
            C = app.MIMO_TableC.Data;
            D = app.MIMO_TableD.Data;
            if isempty(A) || isempty(B) || isempty(C) || isempty(D)
                ss_data = []; return;
            end
            if any(~isfinite(A(:))) || any(~isfinite(B(:))) || ...
               any(~isfinite(C(:))) || any(~isfinite(D(:)))
                ss_data = []; return;
            end
            nDoF = min(m, p);
            ss_data = struct('A',A,'B',B,'C',C,'D',D,...
                'nSt',n,'nIn',m,'nOut',p,'nDoF',nDoF);
        end

        function pids = readMIMOPIDs(app, nDoF)
            pids = cell(1, nDoF);
            for i = 1:nDoF
                if i <= length(app.MIMO_PIDOn) && ~isempty(app.MIMO_PIDOn{i}) ...
                        && app.MIMO_PIDOn{i}.Value
                    Kp = app.MIMO_PIDKp{i}.Value;
                    fi = app.MIMO_PIDFi{i}.Value;
                    fd = app.MIMO_PIDFd{i}.Value;
                    Tf = max(app.MIMO_PIDTf{i}.Value, 1e-6);
                    Ki = Kp * 2*pi*fi;
                    Kd = 0; if 2*pi*fd > 1e-15, Kd = Kp/(2*pi*fd); end
                    pids{i} = struct('Kp',Kp,'Ki',Ki,'Kd',Kd,'Tf',Tf);
                else
                    pids{i} = struct('Kp',1,'Ki',0,'Kd',0,'Tf',0.01);
                end
            end
        end

        function uFn = buildMIMOInputFn(app)
            sig = app.MIMO_SigType.Value;
            amp = app.MIMO_SigAmp.Value;
            off = app.MIMO_SigOff.Value;
            freq = max(app.MIMO_SigFreq.Value, 1e-6);
            td = app.MIMO_SigDelay.Value;
            duty = app.MIMO_SigDuty.Value / 100;
            switch sig
                case 'Step',     uFn = @(t) off + amp*(t>=td);
                case 'Ramp',     uFn = @(t) off + amp*max(t-td,0);
                case 'Sine',     uFn = @(t) off + amp*sin(2*pi*freq*t);
                case 'Square',   uFn = @(t) off + amp*(2*(mod(freq*t,1)<duty)-1);
                case 'Sawtooth', uFn = @(t) off + amp*(2*mod(freq*t,1)-1);
                otherwise,       uFn = @(t) off;
            end
        end

        function x0 = parseMIMOx0(app)
            s = strtrim(app.MIMO_X0.Value);
            if isempty(s) || strcmp(s,'0')
                x0 = []; return;
            end
            vals = str2double(strsplit(s,','));
            x0 = vals(isfinite(vals));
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
            lbl = uilabel(grid,'Text',text,'FontColor',[0.5 0.5 0.55],...
                'FontSize',10,'FontWeight','bold');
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

    %% ===================== STATIC MATH METHODS =====================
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

        % MIMO frequency response (per-channel open-loop)
        function result = mimoFreqResp_calc(ss_data, pids, freqs)
            A = ss_data.A; B = ss_data.B; C = ss_data.C; D = ss_data.D;
            nSt = ss_data.nSt; nDoF = ss_data.nDoF;
            result = cell(nDoF, 1);
            for ch = 1:nDoF
                mags = zeros(1, length(freqs));
                phases = zeros(1, length(freqs));
                for fi = 1:length(freqs)
                    w = freqs(fi); jw = complex(0, w);
                    if nSt > 0
                        M = jw*eye(nSt) - A;
                        bVec = B(:, ch);
                        x = M \ bVec;
                        Gii = complex(D(ch,ch), 0);
                        for k = 1:nSt
                            Gii = Gii + C(ch,k)*x(k);
                        end
                    else
                        Gii = complex(D(ch,ch), 0);
                    end
                    % PID
                    pid = pids{ch};
                    Cpid = complex(pid.Kp, 0);
                    if abs(pid.Ki) > 1e-15
                        Cpid = Cpid + pid.Ki/jw;
                    end
                    if abs(pid.Kd) > 1e-15
                        Cpid = Cpid + pid.Kd*jw/(1+pid.Tf*jw);
                    end
                    Li = Cpid * Gii;
                    mags(fi) = 20*log10(max(abs(Li), 1e-30));
                    phases(fi) = angle(Li)*180/pi;
                end
                for i = 2:length(phases)
                    while phases(i)-phases(i-1)>180, phases(i)=phases(i)-360; end
                    while phases(i)-phases(i-1)<-180, phases(i)=phases(i)+360; end
                end
                result{ch} = struct('m',mags,'ph',phases);
            end
        end

        % MIMO time-domain simulation with per-DoF PID (RK4)
        function data = mimoTimeSim_calc(ss_data, pids, tEnd, nPts, refFn, x0)
            A = ss_data.A; B = ss_data.B; C = ss_data.C; D = ss_data.D;
            nSt = ss_data.nSt; nDoF = ss_data.nDoF;
            nPid = nDoF * 2;
            N = nSt + nPid;
            dt = tEnd / (nPts - 1);

            hasAlgLoop = false(1, nDoF);
            for i = 1:nDoF
                hasAlgLoop(i) = abs(D(i,i)) > 1e-15;
            end

            state = zeros(N, 1);
            if ~isempty(x0)
                for i = 1:min(length(x0), nSt), state(i) = x0(i); end
            end
            ts = zeros(1, nPts);
            ys = zeros(nDoF, nPts);
            rs = zeros(nDoF, nPts);
            unstable = false;

            for kk = 1:nPts
                tc = (kk-1)*dt;
                ts(kk) = tc;
                for ch = 1:nDoF, rs(ch,kk) = refFn(ch, tc); end

                % Compute u, y
                xp = state(1:nSt);
                u = zeros(nDoF, 1);
                e = zeros(nDoF, 1);
                for i = 1:nDoF
                    pid = pids{i};
                    integ = state(nSt+(i-1)*2+1);
                    zf = state(nSt+(i-1)*2+2);
                    Ke = pid.Kp + pid.Kd/pid.Tf;
                    uf = pid.Ki*integ - pid.Kd*zf/pid.Tf;
                    ri = refFn(i, tc);
                    if hasAlgLoop(i)
                        cy = C(i,:)*xp;
                        u(i) = (Ke*(ri-cy)+uf)/(1+Ke*D(i,i));
                        e(i) = ri - cy - D(i,i)*u(i);
                    else
                        yi = C(i,:)*xp;
                        e(i) = ri - yi;
                        u(i) = pid.Kp*e(i) + pid.Ki*integ + pid.Kd*(e(i)-zf)/pid.Tf;
                    end
                end
                y = C*xp + D*u;
                for ch = 1:nDoF, ys(ch,kk) = y(ch); end

                if any(abs(y) > 1e8)
                    unstable = true;
                    for j = kk+1:nPts
                        ts(j) = (j-1)*dt;
                        for ch = 1:nDoF
                            rs(ch,j) = refFn(ch, (j-1)*dt);
                        end
                        ys(:,j) = NaN;
                    end
                    break;
                end

                % RK4 derivative
                ds = zeros(N, 1);
                ds(1:nSt) = A*xp + B*u;
                for i = 1:nDoF
                    ds(nSt+(i-1)*2+1) = e(i);
                    ds(nSt+(i-1)*2+2) = (e(i)-state(nSt+(i-1)*2+2))/pids{i}.Tf;
                end

                % k1
                k1 = ds;
                % k2
                s2 = state + dt/2*k1;
                tc2 = tc + dt/2;
                xp2 = s2(1:nSt); u2 = zeros(nDoF,1); e2 = zeros(nDoF,1);
                for i = 1:nDoF
                    pid=pids{i}; integ2=s2(nSt+(i-1)*2+1); zf2=s2(nSt+(i-1)*2+2);
                    Ke=pid.Kp+pid.Kd/pid.Tf; uf2=pid.Ki*integ2-pid.Kd*zf2/pid.Tf;
                    ri2=refFn(i,tc2);
                    if hasAlgLoop(i), cy2=C(i,:)*xp2; u2(i)=(Ke*(ri2-cy2)+uf2)/(1+Ke*D(i,i)); e2(i)=ri2-cy2-D(i,i)*u2(i);
                    else, yi2=C(i,:)*xp2; e2(i)=ri2-yi2; u2(i)=pid.Kp*e2(i)+pid.Ki*integ2+pid.Kd*(e2(i)-zf2)/pid.Tf; end
                end
                ds2 = zeros(N,1); ds2(1:nSt)=A*xp2+B*u2;
                for i=1:nDoF, ds2(nSt+(i-1)*2+1)=e2(i); ds2(nSt+(i-1)*2+2)=(e2(i)-s2(nSt+(i-1)*2+2))/pids{i}.Tf; end
                k2 = ds2;

                % k3
                s3 = state + dt/2*k2;
                xp3 = s3(1:nSt); u3 = zeros(nDoF,1); e3 = zeros(nDoF,1);
                for i = 1:nDoF
                    pid=pids{i}; integ3=s3(nSt+(i-1)*2+1); zf3=s3(nSt+(i-1)*2+2);
                    Ke=pid.Kp+pid.Kd/pid.Tf; uf3=pid.Ki*integ3-pid.Kd*zf3/pid.Tf;
                    ri3=refFn(i,tc2);
                    if hasAlgLoop(i), cy3=C(i,:)*xp3; u3(i)=(Ke*(ri3-cy3)+uf3)/(1+Ke*D(i,i)); e3(i)=ri3-cy3-D(i,i)*u3(i);
                    else, yi3=C(i,:)*xp3; e3(i)=ri3-yi3; u3(i)=pid.Kp*e3(i)+pid.Ki*integ3+pid.Kd*(e3(i)-zf3)/pid.Tf; end
                end
                ds3 = zeros(N,1); ds3(1:nSt)=A*xp3+B*u3;
                for i=1:nDoF, ds3(nSt+(i-1)*2+1)=e3(i); ds3(nSt+(i-1)*2+2)=(e3(i)-s3(nSt+(i-1)*2+2))/pids{i}.Tf; end
                k3 = ds3;

                % k4
                s4 = state + dt*k3;
                tc4 = tc + dt;
                xp4 = s4(1:nSt); u4 = zeros(nDoF,1); e4 = zeros(nDoF,1);
                for i = 1:nDoF
                    pid=pids{i}; integ4=s4(nSt+(i-1)*2+1); zf4=s4(nSt+(i-1)*2+2);
                    Ke=pid.Kp+pid.Kd/pid.Tf; uf4=pid.Ki*integ4-pid.Kd*zf4/pid.Tf;
                    ri4=refFn(i,tc4);
                    if hasAlgLoop(i), cy4=C(i,:)*xp4; u4(i)=(Ke*(ri4-cy4)+uf4)/(1+Ke*D(i,i)); e4(i)=ri4-cy4-D(i,i)*u4(i);
                    else, yi4=C(i,:)*xp4; e4(i)=ri4-yi4; u4(i)=pid.Kp*e4(i)+pid.Ki*integ4+pid.Kd*(e4(i)-zf4)/pid.Tf; end
                end
                ds4 = zeros(N,1); ds4(1:nSt)=A*xp4+B*u4;
                for i=1:nDoF, ds4(nSt+(i-1)*2+1)=e4(i); ds4(nSt+(i-1)*2+2)=(e4(i)-s4(nSt+(i-1)*2+2))/pids{i}.Tf; end
                k4 = ds4;

                state = state + dt/6*(k1 + 2*k2 + 2*k3 + k4);
            end
            data = struct('t',ts,'ys',ys,'rs',rs,'unstable',unstable);
        end
    end
end

%% ===================== UTILITY FUNCTIONS =====================
function s = tf2onoff(val)
    if val, s = 'on'; else, s = 'off'; end
end

function r = iif(cond, a, b)
    if cond, r = a; else, r = b; end
end
