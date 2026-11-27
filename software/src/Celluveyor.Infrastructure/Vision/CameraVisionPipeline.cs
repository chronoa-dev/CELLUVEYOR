using System.Drawing;
using System.Drawing.Imaging;
using AForge;
using AForge.Imaging;
using AForge.Imaging.Filters;
using AForge.Math.Geometry;
using AForge.Video;
using AForge.Video.DirectShow;
using Celluveyor.Core.Models;
using Celluveyor.Core.Pathfinding;
using SkiaSharp;
using ZXing;
using ZXing.Common;
using ZXing.SkiaSharp;

namespace Celluveyor.Infrastructure.Vision;

/// <summary>Event arguments carrying a newly processed annotated preview image and vision telemetry.</summary>
public sealed class VisionFrameEventArgs : EventArgs
{
    public Bitmap AnnotatedFrame { get; }
    public VisionObservation Observation { get; }

    public VisionFrameEventArgs(Bitmap annotatedFrame, VisionObservation observation)
    {
        AnnotatedFrame = annotatedFrame;
        Observation    = observation;
    }
}

/// <summary>Overhead camera capture, QR decoding, and quadrilateral box pose estimation pipeline.</summary>
public interface IVisionPipeline : IDisposable
{
    bool IsRunning { get; }
    event EventHandler<VisionFrameEventArgs>? FrameProcessed;

    IReadOnlyList<string> GetAvailableCameras();
    bool Start(int cameraIndex, int targetWidth, int targetHeight);
    void Stop();
}

/// <summary>
/// Leak-free AForge + ZXing/SkiaSharp overhead vision pipeline with externalized JSON calibration.
/// Disposes all intermediate GDI+ bitmaps, brushes, pens, and SKBitmaps deterministically every frame.
/// </summary>
public sealed class CameraVisionPipeline : IVisionPipeline
{
    private readonly CelluveyorAppConfig _config;
    private readonly SemaphoreSlim _frameGate = new(1, 1);
    private readonly ZXing.SkiaSharp.BarcodeReader _qrReader;

    private VideoCaptureDevice? _captureDevice;
    private int _targetWidth = 399;
    private int _targetHeight = 487;
    private volatile bool _isRunning;
    private volatile string? _lastDecodedQr;

    public bool IsRunning => _isRunning;
    public event EventHandler<VisionFrameEventArgs>? FrameProcessed;

    public CameraVisionPipeline(CelluveyorAppConfig config)
    {
        _config = config ?? throw new ArgumentNullException(nameof(config));
        _qrReader = new ZXing.SkiaSharp.BarcodeReader
        {
            AutoRotate = true,
            Options = new DecodingOptions
            {
                TryHarder = false,
                PossibleFormats = [BarcodeFormat.QR_CODE]
            }
        };
    }

    public IReadOnlyList<string> GetAvailableCameras()
    {
        try
        {
            var devices = new FilterInfoCollection(FilterCategory.VideoInputDevice);
            var names = new List<string>(devices.Count);
            foreach (FilterInfo info in devices)
            {
                names.Add(info.Name);
            }
            return names;
        }
        catch
        {
            return Array.Empty<string>();
        }
    }

    public bool Start(int cameraIndex, int targetWidth, int targetHeight)
    {
        Stop();

        var devices = new FilterInfoCollection(FilterCategory.VideoInputDevice);
        if (devices.Count == 0)
        {
            return false;
        }

        int safeIndex = Math.Clamp(cameraIndex, 0, devices.Count - 1);
        _targetWidth  = Math.Max(64, targetWidth);
        _targetHeight = Math.Max(64, targetHeight);

        var device = new VideoCaptureDevice(devices[safeIndex].MonikerString);
        if (device.VideoCapabilities.Length > 0)
        {
            int resIdx = Math.Clamp(_config.ResolutionIndex, 0, device.VideoCapabilities.Length - 1);
            device.VideoResolution = device.VideoCapabilities[resIdx];
        }

        device.NewFrame += OnRawCameraFrame;
        _captureDevice = device;
        _isRunning     = true;
        device.Start();
        return true;
    }

    public void Stop()
    {
        _isRunning = false;
        var device = _captureDevice;
        _captureDevice = null;

        if (device is not null)
        {
            device.NewFrame -= OnRawCameraFrame;
            if (device.IsRunning)
            {
                device.SignalToStop();
                device.WaitForStop();
            }
        }
    }

    public void ClearLastQr() => _lastDecodedQr = null;

    private void OnRawCameraFrame(object sender, NewFrameEventArgs eventArgs)
    {
        if (!_isRunning || !_frameGate.Wait(0))
        {
            return;
        }

        try
        {
            using var rawClone = (Bitmap)eventArgs.Frame.Clone();
            using var cropped  = CropSafe(rawClone);
            var workingFrame   = ResizeBitmap(cropped, _targetWidth, _targetHeight);

            try
            {
                string? qrText = TryDecodeQrAndAnnotate(workingFrame);
                if (!string.IsNullOrWhiteSpace(qrText))
                {
                    _lastDecodedQr = qrText;
                }

                var observation = DetectBoxAndAnnotate(workingFrame, _lastDecodedQr);
                FrameProcessed?.Invoke(this, new VisionFrameEventArgs(workingFrame, observation));
                // Ownership of workingFrame passes to subscriber when handlers exist; otherwise dispose
                if (FrameProcessed is null)
                {
                    workingFrame.Dispose();
                }
            }
            catch
            {
                workingFrame.Dispose();
                throw;
            }
        }
        catch
        {
            // Prevent transient frame errors from terminating the DirectShow capture thread
        }
        finally
        {
            _frameGate.Release();
        }
    }

    private Bitmap CropSafe(Bitmap source)
    {
        var desired = new Rectangle(_config.CropX, _config.CropY, _config.CropWidth, _config.CropHeight);
        var bounds  = new Rectangle(0, 0, source.Width, source.Height);
        var clipped = Rectangle.Intersect(bounds, desired);
        if (clipped.Width < 32 || clipped.Height < 32)
        {
            clipped = bounds;
        }

        var cropped = new Bitmap(clipped.Width, clipped.Height, PixelFormat.Format24bppRgb);
        using var g = Graphics.FromImage(cropped);
        g.DrawImage(source, new Rectangle(0, 0, cropped.Width, cropped.Height), clipped, GraphicsUnit.Pixel);
        return cropped;
    }

    private static Bitmap ResizeBitmap(Bitmap source, int width, int height)
    {
        var resized = new Bitmap(width, height, PixelFormat.Format24bppRgb);
        using var g = Graphics.FromImage(resized);
        g.DrawImage(source, 0, 0, width, height);
        return resized;
    }

    private string? TryDecodeQrAndAnnotate(Bitmap frame)
    {
        using var ms = new MemoryStream();
        frame.Save(ms, ImageFormat.Bmp);
        ms.Position = 0;

        using var skBitmap = SKBitmap.Decode(ms);
        if (skBitmap is null)
        {
            return null;
        }

        var luminance = new SKBitmapLuminanceSource(skBitmap);
        Result? result = _qrReader.Decode(luminance);
        if (result is null || string.IsNullOrWhiteSpace(result.Text))
        {
            return null;
        }

        if (result.ResultPoints is { Length: > 0 })
        {
            using var g     = Graphics.FromImage(frame);
            using var font  = new Font("Segoe UI", 11f, FontStyle.Bold);
            using var brush = new SolidBrush(Color.LimeGreen);
            g.DrawString(result.Text, font, brush, result.ResultPoints[0].X, Math.Max(0, result.ResultPoints[0].Y - 18));
        }

        return result.Text;
    }

    private VisionObservation DetectBoxAndAnnotate(Bitmap frame, string? currentQr)
    {
        var grayFilter   = new Grayscale(0.2125, 0.7154, 0.0721);
        var blurFilter   = new GaussianBlur(7, 7);
        var openFilter   = new Opening();
        var cannyFilter  = new CannyEdgeDetector(20, 100);
        var dilateFilter = new Dilatation();
        var erodeFilter  = new Erosion();

        using var gray    = grayFilter.Apply(frame);
        using var blurred = blurFilter.Apply(gray);
        using var opened  = openFilter.Apply(blurred);
        using var edges   = cannyFilter.Apply(opened);
        using var dilated = dilateFilter.Apply(edges);
        using var eroded  = erodeFilter.Apply(dilated);

        var blobCounter = new BlobCounter
        {
            FilterBlobs = true,
            MinWidth    = 80,
            MinHeight   = 80,
            MaxWidth    = 250,
            MaxHeight   = 250
        };
        blobCounter.ProcessImage(eroded);
        Blob[] blobs = blobCounter.GetObjectsInformation();

        int boxCount      = 0;
        int detectedCell  = 0;
        int detectedAngle = 0;
        int centerX       = -1;
        int centerY       = -1;

        var shapeChecker = new SimpleShapeChecker();

        using var g            = Graphics.FromImage(frame);
        using var boxPen       = new Pen(Color.LimeGreen, 2f);
        using var cellBrush    = new SolidBrush(Color.FromArgb(140, Color.Crimson));
        using var centerBrush  = new SolidBrush(Color.Gold);
        using var overlayFont  = new Font("Segoe UI", 9.5f, FontStyle.Bold);
        using var labelBrush   = new SolidBrush(Color.Red);

        // Draw calibrated centers of all 10 hexagonal cells
        for (int i = 0; i < _config.CellCentersPx.Count; i++)
        {
            var pt = _config.CellCentersPx[i];
            g.FillEllipse(cellBrush, pt.X - 3, pt.Y - 3, 6, 6);
        }

        foreach (Blob blob in blobs)
        {
            List<IntPoint> edgePoints = blobCounter.GetBlobsEdgePoints(blob);
            List<IntPoint> corners    = PointsCloud.FindQuadrilateralCorners(edgePoints);

            if (!shapeChecker.IsQuadrilateral(corners) || blob.Area < 100 || corners.Count < 4)
            {
                continue;
            }

            PointF[] poly = corners.Select(p => new PointF(p.X, p.Y)).ToArray();
            g.DrawPolygon(boxPen, poly);

            Rectangle rect = blob.Rectangle;
            centerX = rect.X + (rect.Width / 2);
            centerY = rect.Y + (rect.Height / 2);
            g.FillEllipse(centerBrush, centerX - 4, centerY - 4, 8, 8);

            double edge01 = double.Hypot(corners[0].X - corners[1].X, corners[0].Y - corners[1].Y);
            double edge12 = double.Hypot(corners[2].X - corners[1].X, corners[2].Y - corners[1].Y);
            double rawDeg = edge01 > edge12
                ? Math.Atan2(corners[0].Y - corners[1].Y, corners[0].X - corners[1].X) * 180.0 / Math.PI
                : Math.Atan2(corners[1].Y - corners[2].Y, corners[1].X - corners[2].X) * 180.0 / Math.PI;

            detectedAngle = HexGridPathPlanner.NormalizeBoxAngle(rawDeg);
            detectedCell  = MatchCellId(centerX, centerY);
            boxCount++;

            g.DrawString($"Cell: {detectedCell} | Angle: {detectedAngle}°",
                         overlayFont,
                         labelBrush,
                         corners[0].X,
                         corners[0].Y + 10);
        }

        g.DrawString($"Boxes: {boxCount} | QR: {currentQr ?? "None"}", overlayFont, labelBrush, 8, 8);
        return new VisionObservation(detectedCell, detectedAngle, centerX, centerY, boxCount, currentQr);
    }

    private int MatchCellId(int px, int py)
    {
        int radius = _config.CellMatchRadiusPx;
        for (int i = 0; i < _config.CellCentersPx.Count; i++)
        {
            var c = _config.CellCentersPx[i];
            if (Math.Abs(px - c.X) <= radius && Math.Abs(py - c.Y) <= radius)
            {
                return i + 1;
            }
        }
        return 0;
    }

    public void Dispose()
    {
        Stop();
        _frameGate.Dispose();
    }
}
