using System.Buffers.Binary;
using System.Globalization;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text;
using Industrial.ShapeMatching;

namespace ShapeMatching.Examples;

/// <summary>Small dependency-free file adapter for the examples, not the SDK API.</summary>
internal static class ImageFiles
{
    // P5 8-bit Netpbm only. Header comments are accepted; raster bytes are never
    // treated as whitespace. Reject trailing/missing data instead of guessing.
    internal static GrayImage ReadPgm(string path)
    {
        byte[] input = File.ReadAllBytes(path);
        int offset = 0;
        string Token()
        {
            while (offset < input.Length)
            {
                if (input[offset] == '#')
                { while (offset < input.Length && input[offset] != '\n') offset++; }
                else if (char.IsWhiteSpace((char)input[offset])) offset++;
                else break;
            }
            int start = offset;
            while (offset < input.Length && !char.IsWhiteSpace((char)input[offset]) && input[offset] != '#') offset++;
            if (start == offset) throw new InvalidDataException("Incomplete PGM header.");
            return Encoding.ASCII.GetString(input, start, offset - start);
        }
        if (Token() != "P5") throw new InvalidDataException("Only binary P5 PGM images are supported.");
        int width = int.Parse(Token(), CultureInfo.InvariantCulture), height = int.Parse(Token(), CultureInfo.InvariantCulture);
        if (width <= 0 || height <= 0 || Token() != "255") throw new InvalidDataException("Expected positive dimensions and 8-bit maximum 255.");
        if (offset >= input.Length || !char.IsWhiteSpace((char)input[offset])) throw new InvalidDataException("Missing PGM raster separator.");
        if (input[offset++] == '\r' && offset < input.Length && input[offset] == '\n') offset++;
        if ((long)width * height != input.Length - offset) throw new InvalidDataException("PGM raster length does not match its dimensions.");
        return new GrayImage(input, width, height, offset: offset);
    }

    internal static GrayImage Crop(GrayImage image, int x, int y, int width, int height)
    {
        if (x < 0 || y < 0 || width <= 0 || height <= 0 || (long)x + width > image.Width || (long)y + height > image.Height)
            throw new ArgumentOutOfRangeException(nameof(x), "Crop must be wholly inside the image.");
        return new GrayImage(image.CopyPixels(), width, height, image.Width, checked(y * image.Width + x));
    }

    internal static string Hash(GrayImage image) => Convert.ToHexString(SHA256.HashData(image.CopyPixels()));

    internal static void WriteText(string path, string value)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        File.WriteAllText(path, value);
    }

    internal static void WriteOverlay(string path, GrayImage image, IReadOnlyList<Match> matches)
    {
        static string F(double n) => n.ToString("0.###", CultureInfo.InvariantCulture);
        var svg = new StringBuilder($"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{image.Width}\" height=\"{image.Height}\" viewBox=\"0 0 {image.Width} {image.Height}\">\n");
        svg.Append($"<image width=\"{image.Width}\" height=\"{image.Height}\" href=\"data:image/png;base64,{Convert.ToBase64String(Png(image))}\"/>\n");
        foreach (var hit in matches)
        {
            svg.Append($"<g transform=\"translate({F(hit.X)} {F(hit.Y)}) rotate({F(hit.Angle)}) scale({F(hit.Scale)})\" stroke=\"#00ff60\" fill=\"none\" stroke-width=\"2\">" +
                $"<rect x=\"{F(-(hit.Width - 1) / 2)}\" y=\"{F(-(hit.Height - 1) / 2)}\" width=\"{F(hit.Width - 1)}\" height=\"{F(hit.Height - 1)}\"/>" +
                "<path d=\"M-6 0H6M0 -6V6\"/></g>\n");
            svg.Append($"<text x=\"8\" y=\"22\" fill=\"#00ff60\" stroke=\"black\" stroke-width=\".3\" font-family=\"sans-serif\" font-size=\"16\">score {F(hit.Score)}, angle {F(hit.Angle)}°, scale {F(hit.Scale)}</text>\n");
        }
        svg.Append("</svg>\n");
        WriteText(path, svg.ToString());
    }

    // Encode a PNG using only BCL streams. This keeps example runtime free of
    // System.Drawing, OpenCV and platform-specific image packages.
    internal static byte[] Png(GrayImage image)
    {
        using var output = new MemoryStream();
        output.Write(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 });
        void Chunk(string type, byte[] payload)
        {
            Span<byte> value = stackalloc byte[4];
            BinaryPrimitives.WriteInt32BigEndian(value, payload.Length); output.Write(value);
            byte[] name = Encoding.ASCII.GetBytes(type); output.Write(name); output.Write(payload);
            uint crc = 0xffffffff;
            foreach (byte b in name.Concat(payload))
            {
                crc ^= b;
                for (int bit = 0; bit < 8; bit++) crc = (crc >> 1) ^ ((crc & 1) != 0 ? 0xedb88320U : 0U);
            }
            BinaryPrimitives.WriteUInt32BigEndian(value, crc ^ 0xffffffff); output.Write(value);
        }
        var header = new byte[13];
        BinaryPrimitives.WriteInt32BigEndian(header.AsSpan(0, 4), image.Width);
        BinaryPrimitives.WriteInt32BigEndian(header.AsSpan(4, 4), image.Height);
        header[8] = 8; Chunk("IHDR", header);
        var pixels = image.CopyPixels();
        using var compressed = new MemoryStream();
        using (var z = new ZLibStream(compressed, CompressionLevel.SmallestSize, leaveOpen: true))
            for (int y = 0; y < image.Height; y++) { z.WriteByte(0); z.Write(pixels, y * image.Width, image.Width); }
        Chunk("IDAT", compressed.ToArray()); Chunk("IEND", []);
        return output.ToArray();
    }
}
