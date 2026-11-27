#nullable enable

namespace Celluveyor.Desktop;

partial class MainForm
{
    private System.ComponentModel.IContainer? components;

    private Label lblTitle = null!;
    private GroupBox grpSerial = null!;
    private ComboBox cmbComPort = null!;
    private ComboBox cmbBaudRate = null!;
    private Button btnConnect = null!;

    private GroupBox grpControl = null!;
    private Button btnStart = null!;
    private Button btnStop = null!;
    private Button btnAuto = null!;
    private Button btnManual = null!;
    private Button btnTest = null!;

    private GroupBox grpManual = null!;
    private ComboBox cmbSourceCell = null!;
    private ComboBox cmbDestCell = null!;

    private GroupBox grpTest = null!;
    private RadioButton radPosition = null!;
    private RadioButton radVelocity = null!;
    private ComboBox cmbPositionDeg = null!;
    private ComboBox cmbVelocityRpm = null!;

    private GroupBox grpTelemetry = null!;
    private Label lblCounters = null!;
    private Label lblActivePath = null!;
    private Label lblVisionStatus = null!;

    private PictureBox picHexMap = null!;
    private readonly Button[] cellButtons = new Button[10];

    private GroupBox grpCamera = null!;
    private ComboBox cmbCamera = null!;
    private Button btnToggleCamera = null!;
    private PictureBox picCamera = null!;

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            components?.Dispose();
        }
        base.Dispose(disposing);
    }

    private void InitializeComponent()
    {
        components = new System.ComponentModel.Container();

        SuspendLayout();

        Text          = "CELLUVEYOR - Omnidirectional Sorting Control System";
        ClientSize    = new Size(1220, 720);
        StartPosition = FormStartPosition.CenterScreen;
        FormBorderStyle = FormBorderStyle.FixedSingle;
        MaximizeBox   = false;
        Font          = new Font("Segoe UI", 9.5f);
        BackColor     = Color.FromArgb(245, 247, 250);

        lblTitle = new Label
        {
            Text      = "CELLUVEYOR CONTROL HMI",
            Font      = new Font("Segoe UI", 14f, FontStyle.Bold),
            ForeColor = Color.White,
            BackColor = Color.FromArgb(30, 58, 138),
            TextAlign = ContentAlignment.MiddleCenter,
            Location  = new Point(16, 12),
            Size      = new Size(340, 48)
        };

        // 1. Serial / UART Connection Group
        grpSerial = new GroupBox
        {
            Text     = "UART Connection (Disconnected)",
            Location = new Point(16, 68),
            Size     = new Size(340, 108)
        };

        cmbComPort = new ComboBox
        {
            DropDownStyle = ComboBoxStyle.DropDownList,
            Location      = new Point(14, 28),
            Size          = new Size(145, 26)
        };
        cmbComPort.DropDown += OnComPortDropDown;

        cmbBaudRate = new ComboBox
        {
            DropDownStyle = ComboBoxStyle.DropDownList,
            Location      = new Point(176, 28),
            Size          = new Size(148, 26)
        };
        cmbBaudRate.Items.AddRange(["9600", "38400", "57600", "115200", "230400"]);
        cmbBaudRate.SelectedItem = "115200";

        btnConnect = new Button
        {
            Text      = "Connect",
            Font      = new Font("Segoe UI", 10f, FontStyle.Bold),
            Location  = new Point(95, 62),
            Size      = new Size(150, 34),
            BackColor = Color.White
        };
        btnConnect.Click += OnConnectClick;

        grpSerial.Controls.AddRange([cmbComPort, cmbBaudRate, btnConnect]);

        // 2. Operating Control Group
        grpControl = new GroupBox
        {
            Text     = "System Control",
            Location = new Point(16, 184),
            Size     = new Size(340, 405)
        };

        btnStart = new Button
        {
            Text      = "START",
            Font      = new Font("Segoe UI", 11f, FontStyle.Bold),
            Location  = new Point(18, 26),
            Size      = new Size(145, 44),
            BackColor = Color.White
        };
        btnStart.Click += OnStartClick;

        btnStop = new Button
        {
            Text      = "STOP",
            Font      = new Font("Segoe UI", 11f, FontStyle.Bold),
            Location  = new Point(177, 26),
            Size      = new Size(145, 44),
            BackColor = Color.OrangeRed,
            ForeColor = Color.White
        };
        btnStop.Click += OnStopClick;

        btnAuto = CreateModeButton("AUTO", new Point(18, 82));
        btnAuto.Click += (_, _) => SelectOperatingMode(Celluveyor.Core.Models.OperatingMode.Auto);

        btnManual = CreateModeButton("MANUAL", new Point(125, 82));
        btnManual.Click += (_, _) => SelectOperatingMode(Celluveyor.Core.Models.OperatingMode.Manual);

        btnTest = CreateModeButton("TEST", new Point(232, 82));
        btnTest.Click += (_, _) => SelectOperatingMode(Celluveyor.Core.Models.OperatingMode.Test);

        // Manual sub-group
        grpManual = new GroupBox
        {
            Text     = "Manual Path Routing",
            Location = new Point(12, 136),
            Size     = new Size(316, 114),
            Enabled  = false
        };

        var lblSource = new Label { Text = "Start Cell:", Location = new Point(14, 30), AutoSize = true };
        var lblDest   = new Label { Text = "Target Cell:", Location = new Point(14, 68), AutoSize = true };

        object[] cellItems = ["[1]", "[2]", "[3]", "[4]", "[5]", "[6]", "[7]", "[8]", "[9]", "[10]"];
        cmbSourceCell = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Location = new Point(120, 27), Size = new Size(176, 26) };
        cmbSourceCell.Items.AddRange(cellItems);
        cmbSourceCell.SelectedIndexChanged += (_, _) => RefreshCellHighlights();

        cmbDestCell = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Location = new Point(120, 65), Size = new Size(176, 26) };
        cmbDestCell.Items.AddRange(cellItems);
        cmbDestCell.SelectedIndexChanged += (_, _) => RefreshCellHighlights();

        grpManual.Controls.AddRange([lblSource, lblDest, cmbSourceCell, cmbDestCell]);

        // Diagnostic Test sub-group
        grpTest = new GroupBox
        {
            Text     = "Diagnostic Test Mode",
            Location = new Point(12, 258),
            Size     = new Size(316, 134),
            Enabled  = false
        };

        radPosition = new RadioButton { Text = "Position (deg)", Location = new Point(14, 34), AutoSize = true };
        radPosition.CheckedChanged += OnTestControlTypeChanged;

        radVelocity = new RadioButton { Text = "Velocity (RPM)", Location = new Point(14, 78), AutoSize = true };
        radVelocity.CheckedChanged += OnTestControlTypeChanged;

        cmbPositionDeg = new ComboBox { Location = new Point(142, 32), Size = new Size(154, 26), Enabled = false };
        cmbPositionDeg.Items.AddRange(["0", "60", "-60", "90", "-90", "120", "-120", "180"]);
        cmbPositionDeg.SelectedIndexChanged += (_, _) => ApplyTestSetpointFromUi();
        cmbPositionDeg.KeyDown += OnTestComboKeyDown;

        cmbVelocityRpm = new ComboBox { Location = new Point(142, 76), Size = new Size(154, 26), Enabled = false };
        cmbVelocityRpm.Items.AddRange(["-150", "-100", "-50", "0", "50", "75", "100", "125", "150"]);
        cmbVelocityRpm.SelectedIndexChanged += (_, _) => ApplyTestSetpointFromUi();
        cmbVelocityRpm.KeyDown += OnTestComboKeyDown;

        grpTest.Controls.AddRange([radPosition, radVelocity, cmbPositionDeg, cmbVelocityRpm]);
        grpControl.Controls.AddRange([btnStart, btnStop, btnAuto, btnManual, btnTest, grpManual, grpTest]);

        // 3. Telemetry & Production Counters Group
        grpTelemetry = new GroupBox
        {
            Text     = "Live Telemetry & Production Counters",
            Location = new Point(16, 597),
            Size     = new Size(734, 108)
        };

        lblCounters = new Label
        {
            Text     = "Type 1: 0    |    Type 2: 0    |    Type 3: 0    |    Total Sorted: 0",
            Font     = new Font("Segoe UI", 10.5f, FontStyle.Bold),
            ForeColor = Color.FromArgb(30, 58, 138),
            Location = new Point(14, 24),
            Size     = new Size(704, 24)
        };

        lblActivePath = new Label
        {
            Text     = "Active Path: -",
            Location = new Point(14, 52),
            Size     = new Size(704, 22)
        };

        lblVisionStatus = new Label
        {
            Text     = "Vision: Waiting for camera...",
            Location = new Point(14, 76),
            Size     = new Size(704, 22)
        };

        grpTelemetry.Controls.AddRange([lblCounters, lblActivePath, lblVisionStatus]);

        // 4. Center 10-Cell Interactive Hexagonal Map
        picHexMap = new PictureBox
        {
            Location = new Point(372, 16),
            Size     = new Size(378, 568),
            SizeMode = PictureBoxSizeMode.StretchImage,
            BorderStyle = BorderStyle.FixedSingle
        };

        // Button positions matching the 3-2-3-2 honeycomb map (bottom-to-top rows)
        Point[] cellButtonCoords =
        [
            new(422, 434), new(522, 434), new(622, 434), // Row 0: [1], [2], [3]
            new(472, 332), new(572, 332),                // Row 1: [4], [5]
            new(422, 230), new(522, 230), new(622, 230), // Row 2: [6], [7], [8]
            new(472, 128), new(572, 128)                 // Row 3: [9], [10]
        ];

        for (int i = 0; i < 10; i++)
        {
            int cellId = i + 1;
            var btn = new Button
            {
                Text      = $"[{cellId}]",
                Tag       = cellId,
                Font      = new Font("Segoe UI", 10f, FontStyle.Bold),
                BackColor = Color.White,
                ForeColor = Color.Black,
                FlatStyle = FlatStyle.Flat,
                Location  = cellButtonCoords[i],
                Size      = new Size(76, 38)
            };
            btn.FlatAppearance.BorderSize = 1;
            btn.Click += OnCellButtonClick;
            cellButtons[i] = btn;
        }

        // 5. Right Overhead Camera Group
        grpCamera = new GroupBox
        {
            Text     = "Overhead Computer Vision Feed",
            Location = new Point(766, 12),
            Size     = new Size(438, 693)
        };

        cmbCamera = new ComboBox
        {
            DropDownStyle = ComboBoxStyle.DropDownList,
            Location      = new Point(14, 26),
            Size          = new Size(288, 26)
        };

        btnToggleCamera = new Button
        {
            Text      = "Start Cam",
            Location  = new Point(312, 24),
            Size      = new Size(112, 30),
            BackColor = Color.White
        };
        btnToggleCamera.Click += OnToggleCameraClick;

        picCamera = new PictureBox
        {
            Location    = new Point(14, 66),
            Size        = new Size(410, 610),
            SizeMode    = PictureBoxSizeMode.Zoom,
            BackColor   = Color.FromArgb(24, 24, 28),
            BorderStyle = BorderStyle.FixedSingle
        };

        grpCamera.Controls.AddRange([cmbCamera, btnToggleCamera, picCamera]);

        Controls.AddRange([lblTitle, grpSerial, grpControl, grpTelemetry, grpCamera]);
        Controls.AddRange(cellButtons);
        Controls.Add(picHexMap);

        Load        += OnFormLoad;
        FormClosing += OnFormClosing;

        ResumeLayout(false);
    }

    private static Button CreateModeButton(string label, Point location) => new()
    {
        Text      = label,
        Font      = new Font("Segoe UI", 10f, FontStyle.Bold),
        Location  = location,
        Size      = new Size(92, 42),
        BackColor = Color.White
    };
}
