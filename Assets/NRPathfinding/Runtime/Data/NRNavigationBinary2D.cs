using System;
using System.IO;
using System.Text;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// NRNav 2D binary v1. Bit=1 walkable, row-major, lower-left origin.
    /// Runtime does not depend on UnityEditor or ScriptableObject.
    /// </summary>
    public static class NRNavigationBinary2D
    {
        private const int Version = 3;
        private const int MaxCells = 20000000;

        public static void Write(string path, string mapId, int width, int height,
            Vector2 origin, Vector2 cellSize, byte[] walkableBits)
        {
            Write(path, mapId, width, height, origin, cellSize, walkableBits, NRMovementRules2D.FourWay);
        }

        public static void Write(string path, string mapId, int width, int height,
            Vector2 origin, Vector2 cellSize, byte[] walkableBits, NRMovementRules2D rules)
        {
            Validate(width, height, origin, cellSize);
            if (string.IsNullOrWhiteSpace(path)) throw new ArgumentException("文件路径为空", nameof(path));
            if (string.IsNullOrWhiteSpace(mapId)) throw new ArgumentException("地图 ID 为空", nameof(mapId));
            int expected = (checked(width * height) + 7) / 8;
            if (walkableBits == null || walkableBits.Length != expected)
                throw new ArgumentException("通行位图长度不匹配", nameof(walkableBits));
            string dir = Path.GetDirectoryName(Path.GetFullPath(path));
            Directory.CreateDirectory(dir);
            using (var stream = new FileStream(path, FileMode.Create, FileAccess.Write))
            using (var writer = new BinaryWriter(stream, Encoding.UTF8))
            {
                writer.Write(new byte[] { (byte)'N', (byte)'R', (byte)'N', (byte)'2' });
                writer.Write(Version);
                writer.Write(mapId);
                writer.Write(width);
                writer.Write(height);
                writer.Write(origin.x);
                writer.Write(origin.y);
                writer.Write(cellSize.x);
                writer.Write(cellSize.y);
                writer.Write(walkableBits.Length);
                writer.Write(walkableBits);
                writer.Write(rules.AllowDiagonal);
                writer.Write((int)rules.CornerRule);
                writer.Write((int)rules.DiagonalCostMode);
                writer.Write((int)rules.Topology);
            }
        }

        public static NRWalkabilityData2D Read(byte[] bytes, out NRGrid2DSpace space, out string mapId)
        {
            NRMovementRules2D ignored;
            return Read(bytes, out space, out mapId, out ignored);
        }

        public static NRWalkabilityData2D Read(byte[] bytes, out NRGrid2DSpace space,
            out string mapId, out NRMovementRules2D rules)
        {
            if (bytes == null) throw new ArgumentNullException(nameof(bytes));
            using (var stream = new MemoryStream(bytes, false))
            using (var reader = new BinaryReader(stream, Encoding.UTF8))
            {
                byte[] magic = reader.ReadBytes(4);
                if (magic.Length != 4 || magic[0] != 'N' || magic[1] != 'R' ||
                    magic[2] != 'N' || magic[3] != '2')
                    throw new InvalidDataException("不是 NRNavigation 2D 数据文件");
                int version = reader.ReadInt32();
                if (version != 1 && version != 2 && version != 3)
                    throw new InvalidDataException("不支持的导航数据版本");
                mapId = reader.ReadString();
                int width = reader.ReadInt32();
                int height = reader.ReadInt32();
                Vector2 origin = new Vector2(reader.ReadSingle(), reader.ReadSingle());
                Vector2 cellSize = new Vector2(reader.ReadSingle(), reader.ReadSingle());
                Validate(width, height, origin, cellSize);
                int count = checked(width * height);
                int expected = (count + 7) / 8;
                if (reader.ReadInt32() != expected || stream.Length - stream.Position < expected)
                    throw new InvalidDataException("导航位图长度错误");
                byte[] bits = reader.ReadBytes(expected);
                rules = NRMovementRules2D.FourWay;
                if (version >= 2)
                {
                    if (stream.Length - stream.Position != (version == 3 ? 13 : 9))
                        throw new InvalidDataException("移动规则长度错误");
                    rules.AllowDiagonal = reader.ReadBoolean();
                    int corner = reader.ReadInt32();
                    int cost = reader.ReadInt32();
                    if (corner < 0 || corner > 1 || cost < 0 || cost > 1)
                        throw new InvalidDataException("移动规则值无效");
                    rules.CornerRule = (NRCornerRule2D)corner;
                    rules.DiagonalCostMode = (NRDiagonalCostMode2D)cost;
                    if(version == 3)
                    {
                        int topology=reader.ReadInt32();
                        if(topology<0 || topology>2)throw new InvalidDataException("导航拓扑类型错误");
                        rules.Topology=(NRGridTopology2D)topology;
                    }
                    else rules.Topology=rules.AllowDiagonal?NRGridTopology2D.Square8:NRGridTopology2D.Square4;
                }
                else if (stream.Position != stream.Length)
                    throw new InvalidDataException("旧版导航文件存在额外字节");
                var data = new NRWalkabilityData2D(width, height, false);
                for (int i = 0; i < count; i++)
                    if ((bits[i >> 3] & (1 << (i & 7))) != 0)
                        data.SetWalkable(i % width, i / width, true);
                space = new NRGrid2DSpace(origin, cellSize);
                return data;
            }
        }

        // Backward-compatible legacy method: always returns the old four-way graph.
        // Use ReadNavigationGraph for rules-aware gameplay and editor parity.
        public static NRGrid2DGraph ReadGraph(byte[] bytes, out NRGrid2DSpace space, out string mapId)
        {
            NRMovementRules2D rules;
            NRWalkabilityData2D data = Read(bytes, out space, out mapId, out rules);
            if (rules.Topology != NRGridTopology2D.Square4)
                throw new InvalidOperationException("此文件启用了斜向移动，请改用 ReadNavigationGraph()。");
            return NRGrid2DBuilder.Build(data);
        }

        public static INRGraph ReadNavigationGraph(byte[] bytes, out NRGrid2DSpace space, out string mapId)
        {
            NRMovementRules2D rules;
            NRWalkabilityData2D data = Read(bytes, out space, out mapId, out rules);
            return new NRConfiguredGrid2DGraph(data, space.CellSize, rules);
        }

        private static void Validate(int width, int height, Vector2 origin, Vector2 cellSize)
        {
            if (width <= 0 || height <= 0 || (long)width * height > MaxCells ||
                !Finite(origin.x) || !Finite(origin.y) ||
                !Finite(cellSize.x) || !Finite(cellSize.y) ||
                cellSize.x <= 0 || cellSize.y <= 0)
                throw new InvalidDataException("导航网格尺寸或空间参数无效");
        }

        private static bool Finite(float f) => !float.IsNaN(f) && !float.IsInfinity(f);
    }
}
