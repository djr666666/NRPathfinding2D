
using System;

namespace NRPathfinding
{
    /// <summary>
    /// 二维导航遮罩烘焙器。
    /// 将自动生成数据与人工覆盖数据合并。
    /// </summary>
    public static class NRGrid2DMaskBaker
    {
        public static NRWalkabilityData2D Bake(
            NRWalkabilityData2D autoData,
            NRNavigationOverride2D manualData)
        {
            if (autoData == null)
            {
                throw new ArgumentNullException(
                    nameof(autoData));
            }

            if (manualData == null)
            {
                throw new ArgumentNullException(
                    nameof(manualData));
            }

            // 两份数据必须使用相同的网格尺寸
            if (autoData.Width != manualData.Width ||
                autoData.Height != manualData.Height)
            {
                throw new ArgumentException(
                    "自动数据与人工覆盖数据的网格尺寸不一致。");
            }

            // 创建独立的合并结果，不修改原始数据
            NRWalkabilityData2D bakedData =
                new NRWalkabilityData2D(
                    autoData.Width,
                    autoData.Height);

            for (int y = 0; y < autoData.Height; y++)
            {
                for (int x = 0; x < autoData.Width; x++)
                {
                    bool walkable =
                        autoData.IsWalkable(x, y);

                    NRWalkabilityOverride overrideValue =
                        manualData.Get(x, y);

                    switch (overrideValue)
                    {
                        case NRWalkabilityOverride.Walkable:
                            walkable = true;
                            break;

                        case NRWalkabilityOverride.Blocked:
                            walkable = false;
                            break;

                        case NRWalkabilityOverride.None:
                            // 没有人工修改，保留自动结果
                            break;

                        default:
                            throw new InvalidOperationException(
                                $"格子 ({x},{y}) 存在未知覆盖状态。");
                    }

                    bakedData.SetWalkable(
                        x, y, walkable);
                }
            }

            return bakedData;
        }
    }
}
