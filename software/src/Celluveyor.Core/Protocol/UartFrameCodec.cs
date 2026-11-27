using System.Buffers.Binary;
using Celluveyor.Core.Models;

namespace Celluveyor.Core.Protocol;

/// <summary>
/// Bit-exact C# implementation of the 16-byte framed binary UART protocol shared with
/// <c>firmware/common/src/celluveyor_uart_protocol.c</c> (SOF 0xAA 0x55 + CRC-8/SMBUS).
/// </summary>
public static class UartFrameCodec
{
    public const byte Sof0 = 0xAA;
    public const byte Sof1 = 0x55;
    public const int PayloadSize = 13;
    public const int FrameSize = 16;

    /// <summary>
    /// Computes CRC-8/SMBUS (polynomial 0x07, init 0x00, MSB-first, no reflection).
    /// Standard check vector: ComputeCrc8("123456789") == 0xF4.
    /// </summary>
    public static byte ComputeCrc8(ReadOnlySpan<byte> data)
    {
        byte crc = 0x00;
        foreach (byte b in data)
        {
            crc ^= b;
            for (int bit = 0; bit < 8; bit++)
            {
                crc = (crc & 0x80) != 0 ? (byte)((crc << 1) ^ 0x07) : (byte)(crc << 1);
            }
        }
        return crc;
    }

    /// <summary>Encodes a <see cref="ConveyorCommand"/> into a 16-byte wire frame.</summary>
    public static byte[] Encode(ConveyorCommand command)
    {
        ArgumentNullException.ThrowIfNull(command);
        if (command.Path.Length != ConveyorCommand.MaxPathLength)
        {
            throw new ArgumentException($"Path must contain exactly {ConveyorCommand.MaxPathLength} slots.", nameof(command));
        }

        var frame = new byte[FrameSize];
        frame[0] = Sof0;
        frame[1] = Sof1;
        frame[2] = (byte)command.State;
        frame[3] = (byte)command.Mode;
        BinaryPrimitives.WriteInt16LittleEndian(frame.AsSpan(4, 2), command.AngleOrSetpoint);
        BinaryPrimitives.WriteInt16LittleEndian(frame.AsSpan(6, 2), command.PosXOrTestControl);
        BinaryPrimitives.WriteInt16LittleEndian(frame.AsSpan(8, 2), command.PosY);

        for (int i = 0; i < ConveyorCommand.MaxPathLength; i++)
        {
            frame[10 + i] = unchecked((byte)command.Path[i]);
        }

        frame[14] = command.Reserved;
        frame[15] = ComputeCrc8(frame.AsSpan(2, PayloadSize));
        return frame;
    }

    /// <summary>Attempts to decode and validate a 16-byte wire frame.</summary>
    public static bool TryDecode(ReadOnlySpan<byte> frame, out ConveyorCommand? command)
    {
        command = null;
        if (frame.Length < FrameSize || frame[0] != Sof0 || frame[1] != Sof1)
        {
            return false;
        }

        byte expectedCrc = ComputeCrc8(frame.Slice(2, PayloadSize));
        if (frame[15] != expectedCrc)
        {
            return false;
        }

        var path = new sbyte[ConveyorCommand.MaxPathLength];
        for (int i = 0; i < ConveyorCommand.MaxPathLength; i++)
        {
            path[i] = unchecked((sbyte)frame[10 + i]);
        }

        command = new ConveyorCommand
        {
            State             = (SystemState)frame[2],
            Mode              = (OperatingMode)frame[3],
            AngleOrSetpoint   = BinaryPrimitives.ReadInt16LittleEndian(frame.Slice(4, 2)),
            PosXOrTestControl = BinaryPrimitives.ReadInt16LittleEndian(frame.Slice(6, 2)),
            PosY              = BinaryPrimitives.ReadInt16LittleEndian(frame.Slice(8, 2)),
            Path              = path,
            Reserved          = frame[14]
        };
        return true;
    }
}
