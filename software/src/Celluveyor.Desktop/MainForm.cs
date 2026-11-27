using Celluveyor.Core.Models;
using Celluveyor.Core.Pathfinding;
using Celluveyor.Core.Services;
using Celluveyor.Infrastructure.Logging;
using Celluveyor.Infrastructure.Serial;
using Celluveyor.Infrastructure.Vision;

namespace Celluveyor.Desktop;

/// <summary>
/// Thin WinForms presentation layer delegating path planning, AUTO sorting FSM,
/// CRC-8 UART framing, vision processing, and Excel logging to injected services.
/// </summary>
public partial class MainForm : Form
{
    private readonly CelluveyorAppConfig _config;
    private readonly HexGridPathPlanner _planner;
    private readonly AutoSortingEngine _autoEngine;
    private readonly ISerialTransport _serial;
    private readonly IVisionPipeline _vision;
    private readonly IProductionLogger _logger;

    private readonly System.Windows.Forms.Timer _controlTimer;
    private readonly System.Timers.Timer _logTimer;

    private SystemState _state = SystemState.Stopped;
    private OperatingMode _mode = OperatingMode.None;
    private TestControlMode _testControlMode = TestControlMode.None;
    private short _testSetpoint; // Isolated from camera VisionObservation.BoxAngleDegrees!

    private readonly object _obsLock = new();
    private VisionObservation _latestObservation = new(0, 0, -1, -1, 0, null);
    private sbyte[] _pendingPath = ConveyorCommand.FromCellPath(null);

    public MainForm(
        CelluveyorAppConfig config,
        HexGridPathPlanner planner,
        AutoSortingEngine autoEngine,
        ISerialTransport serial,
        IVisionPipeline vision,
        IProductionLogger logger)
    {
        _config     = config;
        _planner    = planner;
        _autoEngine = autoEngine;
        _serial     = serial;
        _vision     = vision;
        _logger     = logger;

        InitializeComponent();

        _controlTimer = new System.Windows.Forms.Timer { Interval = 100 };
        _controlTimer.Tick += OnControlTimerTick;

        _logTimer = new System.Timers.Timer(Math.Max(1000, _config.LogIntervalMs)) { AutoReset = true };
        _logTimer.Elapsed += OnProductionLogTimerElapsed;

        _vision.FrameProcessed += OnVisionFrameProcessed;
    }

    private void OnFormLoad(object? sender, EventArgs e)
    {
        LoadHexMapBackground();
        RefreshCameraList();
        RefreshComPorts();
        _logTimer.Start();

        if (cmbCamera.Items.Count > 0)
        {
            StartSelectedCamera();
        }
        else
        {
            lblVisionStatus.Text = "Vision: No camera detected (offline HMI mode).";
        }
    }

    private void LoadHexMapBackground()
    {
        string mapPath = Path.Combine(AppContext.BaseDirectory, "Assets", "hex_layout_ui.png");
        if (File.Exists(mapPath))
        {
            picHexMap.Image = Image.FromFile(mapPath);
        }
    }

    private void RefreshComPorts()
    {
        cmbComPort.Items.Clear();
        foreach (string port in _serial.GetAvailablePorts())
        {
            cmbComPort.Items.Add(port);
        }
        if (cmbComPort.Items.Count > 0 && cmbComPort.SelectedIndex < 0)
        {
            cmbComPort.SelectedIndex = 0;
        }
    }

    private void RefreshCameraList()
    {
        cmbCamera.Items.Clear();
        foreach (string cam in _vision.GetAvailableCameras())
        {
            cmbCamera.Items.Add(cam);
        }
        if (cmbCamera.Items.Count > 0)
        {
            cmbCamera.SelectedIndex = Math.Clamp(_config.CameraIndex, 0, cmbCamera.Items.Count - 1);
        }
    }

    private void StartSelectedCamera()
    {
        if (cmbCamera.SelectedIndex < 0)
        {
            return;
        }

        if (_vision.Start(cmbCamera.SelectedIndex, picCamera.Width, picCamera.Height))
        {
            btnToggleCamera.Text = "Stop Cam";
            lblVisionStatus.Text = $"Vision: Streaming ({cmbCamera.SelectedItem})";
        }
    }

    private void OnToggleCameraClick(object? sender, EventArgs e)
    {
        if (_vision.IsRunning)
        {
            _vision.Stop();
            btnToggleCamera.Text = "Start Cam";
            lblVisionStatus.Text = "Vision: Stopped.";
        }
        else
        {
            RefreshCameraList();
            StartSelectedCamera();
        }
    }

    private void OnComPortDropDown(object? sender, EventArgs e) => RefreshComPorts();

    private void OnConnectClick(object? sender, EventArgs e)
    {
        if (_serial.IsConnected)
        {
            StopExecution();
            _serial.Disconnect();
            UpdateConnectionUi(false);
            return;
        }

        if (cmbComPort.SelectedItem is not string portName)
        {
            MessageBox.Show("Please select a COM port.", "UART Connection", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        if (!int.TryParse(cmbBaudRate.SelectedItem?.ToString(), out int baudRate))
        {
            baudRate = _config.DefaultBaudRate;
        }

        try
        {
            _serial.Connect(portName, baudRate);
            UpdateConnectionUi(true, portName);
        }
        catch (Exception ex)
        {
            MessageBox.Show($"Failed to connect to {portName}: {ex.Message}", "UART Error", MessageBoxButtons.OK, MessageBoxIcon.Error);
            UpdateConnectionUi(false);
        }
    }

    private void UpdateConnectionUi(bool connected, string? portName = null)
    {
        btnConnect.Text      = connected ? "Disconnect" : "Connect";
        btnConnect.BackColor = connected ? Color.PaleGreen : Color.White;
        grpSerial.Text       = connected ? $"UART Connection ({portName} Connected)" : "UART Connection (Disconnected)";
    }

    private void SelectOperatingMode(OperatingMode newMode)
    {
        if (_state == SystemState.Running)
        {
            MessageBox.Show($"Please stop {_mode} mode before switching modes.", "Mode Locked", MessageBoxButtons.OK, MessageBoxIcon.Information);
            return;
        }

        _mode = newMode;
        btnAuto.BackColor   = _mode == OperatingMode.Auto   ? Color.DeepSkyBlue : Color.White;
        btnManual.BackColor = _mode == OperatingMode.Manual ? Color.DeepSkyBlue : Color.White;
        btnTest.BackColor   = _mode == OperatingMode.Test   ? Color.DeepSkyBlue : Color.White;

        grpManual.Enabled = _mode == OperatingMode.Manual;
        grpTest.Enabled   = _mode == OperatingMode.Test;

        if (_mode != OperatingMode.Manual)
        {
            cmbSourceCell.SelectedIndex = -1;
            cmbDestCell.SelectedIndex   = -1;
            lblActivePath.Text          = "Active Path: -";
        }

        RefreshCellHighlights();
    }

    private void OnCellButtonClick(object? sender, EventArgs e)
    {
        if (_mode != OperatingMode.Manual || _state == SystemState.Running)
        {
            return;
        }

        if (sender is not Button btn || btn.Tag is not int cellId)
        {
            return;
        }

        int zeroIdx = cellId - 1;
        if (cmbSourceCell.SelectedIndex < 0)
        {
            cmbSourceCell.SelectedIndex = zeroIdx;
        }
        else if (cmbDestCell.SelectedIndex < 0)
        {
            cmbDestCell.SelectedIndex = zeroIdx;
        }
        else
        {
            cmbDestCell.SelectedIndex   = -1;
            cmbSourceCell.SelectedIndex = zeroIdx;
        }

        RefreshCellHighlights();
    }

    private void RefreshCellHighlights()
    {
        for (int i = 0; i < cellButtons.Length; i++)
        {
            bool highlighted = _mode == OperatingMode.Test && _state == SystemState.Running
                || i == cmbSourceCell.SelectedIndex
                || i == cmbDestCell.SelectedIndex;
            cellButtons[i].BackColor = highlighted ? Color.DeepSkyBlue : Color.White;
        }
    }

    private void OnStartClick(object? sender, EventArgs e)
    {
        if (!_serial.IsConnected)
        {
            MessageBox.Show("Please connect to the STM32 Master UART port first.", "Not Connected", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        if (_mode == OperatingMode.None)
        {
            MessageBox.Show("Please select an operating mode (AUTO, MANUAL, or TEST).", "Mode Required", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        if (_state == SystemState.Running)
        {
            return;
        }

        if (_mode == OperatingMode.Manual)
        {
            if (cmbSourceCell.SelectedIndex < 0 || cmbDestCell.SelectedIndex < 0)
            {
                MessageBox.Show("Please select both Start and Target cells.", "Invalid Path", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }
            if (cmbSourceCell.SelectedIndex == cmbDestCell.SelectedIndex)
            {
                MessageBox.Show("Start and Target cells must be different.", "Invalid Path", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                return;
            }

            var path = _planner.FindShortestPath(cmbSourceCell.SelectedIndex + 1, cmbDestCell.SelectedIndex + 1);
            _pendingPath       = ConveyorCommand.FromCellPath(path);
            lblActivePath.Text = "Active Path: " + string.Join(" -> ", path.Select(id => $"[{id}]"));
        }
        else if (_mode == OperatingMode.Auto)
        {
            _autoEngine.ResetSession();
            _pendingPath       = ConveyorCommand.FromCellPath(null);
            lblActivePath.Text = "Active Path: Waiting for package QR at input cells [1..3]...";
        }

        _state             = SystemState.Running;
        btnStart.BackColor = Color.SeaGreen;
        btnStart.ForeColor = Color.White;
        btnStop.BackColor  = Color.White;
        btnStop.ForeColor  = Color.Black;
        RefreshCellHighlights();

        TransmitCurrentCommand(consumePendingPath: true);
        _controlTimer.Start();
    }

    private void OnStopClick(object? sender, EventArgs e) => StopExecution();

    private void StopExecution()
    {
        _controlTimer.Stop();
        _state       = SystemState.Stopped;
        _pendingPath = ConveyorCommand.FromCellPath(null);
        _autoEngine.ResetSession();

        btnStart.BackColor = Color.White;
        btnStart.ForeColor = Color.Black;
        btnStop.BackColor  = Color.OrangeRed;
        btnStop.ForeColor  = Color.White;

        if (_serial.IsConnected)
        {
            TransmitCurrentCommand(consumePendingPath: true);
        }

        RefreshCellHighlights();
    }

    private void OnTestControlTypeChanged(object? sender, EventArgs e)
    {
        cmbPositionDeg.Enabled = radPosition.Checked;
        cmbVelocityRpm.Enabled = radVelocity.Checked;
        _testControlMode = radPosition.Checked
            ? TestControlMode.Position
            : radVelocity.Checked ? TestControlMode.Velocity : TestControlMode.None;
    }

    private void OnTestComboKeyDown(object? sender, KeyEventArgs e)
    {
        if (e.KeyCode == Keys.Enter)
        {
            e.SuppressKeyPress = true;
            ApplyTestSetpointFromUi();
        }
    }

    private void ApplyTestSetpointFromUi()
    {
        if (_mode != OperatingMode.Test)
        {
            return;
        }

        string rawText = _testControlMode == TestControlMode.Position ? cmbPositionDeg.Text : cmbVelocityRpm.Text;
        if (!short.TryParse(rawText, out short value))
        {
            MessageBox.Show("Please enter a valid integer setpoint.", "Invalid Input", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }

        if (_testControlMode == TestControlMode.Velocity && Math.Abs((int)value) > _config.MaxTestVelocityRpm)
        {
            MessageBox.Show($"Motor velocity must be between -{_config.MaxTestVelocityRpm} and +{_config.MaxTestVelocityRpm} RPM.",
                            "Out of Range",
                            MessageBoxButtons.OK,
                            MessageBoxIcon.Warning);
            return;
        }

        _testSetpoint = value;
        if (_state == SystemState.Running && _serial.IsConnected)
        {
            TransmitCurrentCommand(consumePendingPath: false);
        }
    }

    private void OnControlTimerTick(object? sender, EventArgs e)
    {
        if (_state != SystemState.Running || !_serial.IsConnected)
        {
            return;
        }

        VisionObservation obs = GetLatestObservation();

        if (_mode == OperatingMode.Auto)
        {
            var step = _autoEngine.Step(obs);
            if (step.ShouldDispatchPath && step.DispatchedPath is not null)
            {
                _pendingPath       = ConveyorCommand.FromCellPath(step.DispatchedPath);
                lblActivePath.Text = $"Active Path ({step.ActiveCategory}): " +
                                     string.Join(" -> ", step.DispatchedPath.Select(id => $"[{id}]"));
            }
            else if (step.PackageArrived)
            {
                if (_vision is CameraVisionPipeline cam)
                {
                    cam.ClearLastQr();
                }
                UpdateCounterLabels();
                lblActivePath.Text = $"Delivered {step.ActiveCategory} to [{step.ActiveDestinationCellId}]. Waiting for next package...";
            }
        }

        if (_mode == OperatingMode.Auto || _mode == OperatingMode.Manual)
        {
            TransmitCurrentCommand(consumePendingPath: true);
        }
    }

    private void TransmitCurrentCommand(bool consumePendingPath)
    {
        VisionObservation obs = GetLatestObservation();
        GridCoordinate coord  = _planner.GetCoordinate(obs.DetectedCellId);

        ConveyorCommand cmd = _mode == OperatingMode.Test
            ? new ConveyorCommand
            {
                State             = _state,
                Mode              = _mode,
                AngleOrSetpoint   = _testSetpoint,
                PosXOrTestControl = (short)_testControlMode,
                PosY              = 0,
                Path              = ConveyorCommand.FromCellPath(null)
            }
            : new ConveyorCommand
            {
                State             = _state,
                Mode              = _mode,
                AngleOrSetpoint   = (short)obs.BoxAngleDegrees,
                PosXOrTestControl = coord.X,
                PosY              = coord.Y,
                Path              = (sbyte[])_pendingPath.Clone()
            };

        if (consumePendingPath)
        {
            _pendingPath = ConveyorCommand.FromCellPath(null);
        }

        try
        {
            _serial.SendCommand(cmd);
        }
        catch (Exception ex)
        {
            _controlTimer.Stop();
            _state = SystemState.Stopped;
            _serial.Disconnect();
            UpdateConnectionUi(false);
            MessageBox.Show($"Serial communication lost: {ex.Message}", "UART Error", MessageBoxButtons.OK, MessageBoxIcon.Error);
        }
    }

    private void OnVisionFrameProcessed(object? sender, VisionFrameEventArgs e)
    {
        lock (_obsLock)
        {
            _latestObservation = e.Observation;
        }

        if (IsDisposed || !IsHandleCreated)
        {
            e.AnnotatedFrame.Dispose();
            return;
        }

        try
        {
            BeginInvoke(() =>
            {
                if (IsDisposed)
                {
                    e.AnnotatedFrame.Dispose();
                    return;
                }

                var old = picCamera.Image;
                picCamera.Image = e.AnnotatedFrame;
                old?.Dispose();

                lblVisionStatus.Text =
                    $"Vision: Cell=[{e.Observation.DetectedCellId}] | Angle={e.Observation.BoxAngleDegrees}° | Boxes={e.Observation.BoxCount} | QR={e.Observation.QrPayload ?? "-"}";
            });
        }
        catch
        {
            e.AnnotatedFrame.Dispose();
        }
    }

    private VisionObservation GetLatestObservation()
    {
        lock (_obsLock)
        {
            return _latestObservation;
        }
    }

    private void UpdateCounterLabels()
    {
        int t1 = _autoEngine.GetSortedCount("Type 1");
        int t2 = _autoEngine.GetSortedCount("Type 2");
        int t3 = _autoEngine.GetSortedCount("Type 3");
        lblCounters.Text = $"Type 1: {t1}    |    Type 2: {t2}    |    Type 3: {t3}    |    Total Sorted: {_autoEngine.TotalSortedCount}";
    }

    private void OnProductionLogTimerElapsed(object? sender, System.Timers.ElapsedEventArgs e)
    {
        try
        {
            int speed = _state != SystemState.Running
                ? 0
                : _mode == OperatingMode.Test && _testControlMode == TestControlMode.Velocity
                    ? _testSetpoint
                    : 150;

            var entry = new ProductionLogEntry(
                Timestamp: DateTime.Now,
                Mode: _mode,
                State: _state,
                ConveyorSpeedRpm: speed,
                Type1Count: _autoEngine.GetSortedCount("Type 1"),
                Type2Count: _autoEngine.GetSortedCount("Type 2"),
                Type3Count: _autoEngine.GetSortedCount("Type 3"));

            _logger.AppendEntry(entry);
        }
        catch
        {
            // Logging errors must never interrupt real-time conveyor operation
        }
    }

    private void OnFormClosing(object? sender, FormClosingEventArgs e)
    {
        _controlTimer.Stop();
        _logTimer.Stop();
        _logTimer.Dispose();

        _vision.FrameProcessed -= OnVisionFrameProcessed;
        _vision.Stop();

        if (_serial.IsConnected)
        {
            try
            {
                _state = SystemState.Stopped;
                TransmitCurrentCommand(consumePendingPath: true);
            }
            catch
            {
                // Best-effort stop on shutdown
            }
            _serial.Disconnect();
        }

        var camImg = picCamera.Image;
        picCamera.Image = null;
        camImg?.Dispose();

        var mapImg = picHexMap.Image;
        picHexMap.Image = null;
        mapImg?.Dispose();
    }
}
