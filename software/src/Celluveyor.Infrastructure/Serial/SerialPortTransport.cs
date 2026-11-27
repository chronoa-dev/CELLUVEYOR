using System.IO.Ports;
using System.Text.RegularExpressions;
using Celluveyor.Core.Models;
using Celluveyor.Core.Protocol;

namespace Celluveyor.Infrastructure.Serial;

/// <summary>Transport abstraction for communicating framed binary commands to the STM32 Master.</summary>
public interface ISerialTransport : IDisposable
{
    bool IsConnected { get; }
    string? ConnectedPortName { get; }

    IReadOnlyList<string> GetAvailablePorts();
    void Connect(string portName, int baudRate);
    void Disconnect();
    void SendCommand(ConveyorCommand command);
}

/// <summary>
/// Thread-safe UART transport over <see cref="SerialPort"/> supporting all standard USB-UART bridges
/// (CP210x, CH340, FTDI, PL2303, STM32 VCP) with CRC-8 framed packets.
/// </summary>
public sealed partial class SerialPortTransport : ISerialTransport
{
    private readonly object _sync = new();
    private SerialPort? _port;

    public bool IsConnected
    {
        get
        {
            lock (_sync)
            {
                return _port is { IsOpen: true };
            }
        }
    }

    public string? ConnectedPortName
    {
        get
        {
            lock (_sync)
            {
                return _port is { IsOpen: true } ? _port.PortName : null;
            }
        }
    }

    public IReadOnlyList<string> GetAvailablePorts()
    {
        return SerialPort.GetPortNames()
            .OrderBy(ExtractPortNumber)
            .ThenBy(p => p, StringComparer.OrdinalIgnoreCase)
            .ToArray();
    }

    public void Connect(string portName, int baudRate)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(portName);
        if (baudRate <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(baudRate), "Baud rate must be positive.");
        }

        lock (_sync)
        {
            DisconnectInternal();

            var port = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One)
            {
                Handshake    = Handshake.None,
                WriteTimeout = 500,
                ReadTimeout  = 500
            };
            port.Open();
            _port = port;
        }
    }

    public void Disconnect()
    {
        lock (_sync)
        {
            DisconnectInternal();
        }
    }

    public void SendCommand(ConveyorCommand command)
    {
        byte[] frame = UartFrameCodec.Encode(command);

        lock (_sync)
        {
            if (_port is not { IsOpen: true })
            {
                throw new InvalidOperationException("Serial port is not connected.");
            }
            _port.Write(frame, 0, frame.Length);
        }
    }

    public void Dispose()
    {
        Disconnect();
    }

    private void DisconnectInternal()
    {
        if (_port is null)
        {
            return;
        }

        try
        {
            if (_port.IsOpen)
            {
                _port.Close();
            }
        }
        finally
        {
            _port.Dispose();
            _port = null;
        }
    }

    private static int ExtractPortNumber(string portName)
    {
        var match = ComPortNumberRegex().Match(portName);
        return match.Success && int.TryParse(match.Groups[1].Value, out int num) ? num : int.MaxValue;
    }

    [GeneratedRegex(@"^COM(\d+)$", RegexOptions.IgnoreCase)]
    private static partial Regex ComPortNumberRegex();
}
