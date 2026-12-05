
using System;
using System.Collections.Generic;

namespace NRPathfinding
{
    /// <summary>
    /// 保存二维导航网格的人工修改数据。
    /// 与自动生成的通行数据独立存储。
    /// </summary>
    public sealed class NRNavigationOverride2D
    {
        private readonly NRWalkabilityOverride[] overrides;

        public int Width { get; }
        public int Height { get; }

        public NRNavigationOverride2D(int width, int height)
        {
            if (width <= 0 || height <= 0)
                throw new ArgumentOutOfRangeException(
                    nameof(width),
                    "宽度和高度必须大于 0。");

            Width = width;
            Height = height;

            overrides = new NRWalkabilityOverride[
                checked(width * height)
            ];
        }

        private int GetIndex(int x, int y)
        {
            if (x < 0 || x >= Width ||
                y < 0 || y >= Height)
            {
                throw new ArgumentOutOfRangeException(
                    nameof(x),
                    $"格子 ({x},{y}) 超出范围。");
            }

            return y * Width + x;
        }

        public NRWalkabilityOverride Get(int x, int y)
        {
            return overrides[GetIndex(x, y)];
        }

        public void Set(
            int x,
            int y,
            NRWalkabilityOverride value)
        {
            if (value != NRWalkabilityOverride.None &&
                value != NRWalkabilityOverride.Walkable &&
                value != NRWalkabilityOverride.Blocked)
            {
                throw new ArgumentOutOfRangeException(
                    nameof(value));
            }

            overrides[GetIndex(x, y)] = value;
        }

        public void Clear(int x, int y)
        {
            overrides[GetIndex(x, y)] =
                NRWalkabilityOverride.None;
        }

        public void ClearAll()
        {
            Array.Fill(
                overrides,
                NRWalkabilityOverride.None
            );
        }


        public void ExportRecords(
            List<NRNavigationCellOverrideRecord> results)
        {
            if (results == null)
                throw new ArgumentNullException(nameof(results));

            results.Clear();

            for (int y = 0; y < Height; y++)
            {
                for (int x = 0; x < Width; x++)
                {
                    NRWalkabilityOverride state = Get(x, y);

                    if (state == NRWalkabilityOverride.None)
                        continue;

                    results.Add(
                        new NRNavigationCellOverrideRecord
                        {
                            X = x,
                            Y = y,
                            State = (byte)state
                        });
                }
            }
        }

        public void ImportRecords(
            IReadOnlyList<NRNavigationCellOverrideRecord> records)
        {
            if (records == null)
                throw new ArgumentNullException(nameof(records));

            // 先验证，避免错误数据导致部分导入
            foreach (var record in records)
            {
                if (record == null ||
                    record.X < 0 || record.X >= Width ||
                    record.Y < 0 || record.Y >= Height ||
                    (record.State != 1 && record.State != 2))
                {
                    throw new ArgumentException(
                        "人工覆盖记录包含无效数据。");
                }
            }

            ClearAll();

            foreach (var record in records)
            {
                Set(
                    record.X,
                    record.Y,
                    (NRWalkabilityOverride)record.State);
            }
        }

    }
}
