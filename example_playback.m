% Example: How to use the MIMO Data Playback tab
% This script creates sample timeseries data and loads it into the app

%% Create sample trajectory data
t = 0:0.01:10;  % 10 seconds, 0.01s timestep

% Circular tilt pattern: 5° amplitude, 0.5 Hz rotation
rx_data = 5 * cos(2*pi*0.5*t);  % Tilt around X (degrees)
ry_data = 5 * sin(2*pi*0.5*t);  % Tilt around Y (degrees)

% Vertical oscillation: 0.1m amplitude, 0.2 Hz
z_data = 0.1 * sin(2*pi*0.2*t);  % Vertical position (meters)

%% Create timeseries objects (required format)
ts_rx = timeseries(rx_data, t, 'Name', 'Rx_Tilt');
ts_rx.DataInfo.Units = 'degrees';

ts_ry = timeseries(ry_data, t, 'Name', 'Ry_Tilt');
ts_ry.DataInfo.Units = 'degrees';

ts_z = timeseries(z_data, t, 'Name', 'Z_Position');
ts_z.DataInfo.Units = 'meters';

%% Display info
disp('✓ Timeseries data created:');
disp(['  Duration: ' num2str(t(end)) ' seconds']);
disp(['  Samples: ' num2str(length(t))]);
disp(['  Variables in workspace: ts_rx, ts_ry, ts_z']);
disp(' ');
disp('Now you can:');
disp('  1. Launch the app: app = ControlTunerApp();');
disp('  2. Go to MIMO tab');
disp('  3. Go to "Data Playback" tab');
disp('  4. Click "Load Workspace Data..."');
disp('  5. Click "Play Loaded Data"');
