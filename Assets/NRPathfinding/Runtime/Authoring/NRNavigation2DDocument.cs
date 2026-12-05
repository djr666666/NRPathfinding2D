
using System;
using System.Collections.Generic;

namespace NRPathfinding
{
    /// <summary>
    /// 导航编辑文档。
    /// 不依赖 ScriptableObject。
    /// </summary>
    [Serializable]
    public sealed class NRNavigation2DDocument
    {
        public int Version = 1;

        public string MapId;

        public float OriginX;
        public float OriginY;

        public float CellSizeX;
        public float CellSizeY;

        public int Width;
        public int Height;

        // 保存人工修改过的格子
        public List<NRNavigationCellOverrideRecord>
            ManualOverrides =
                new List<NRNavigationCellOverrideRecord>();
    }

    /// <summary>
    /// 单个格子的人工修改记录。
    /// </summary>
    [Serializable]
    public sealed class NRNavigationCellOverrideRecord
    {
        public int X;
        public int Y;

        // 1 = Walkable
        // 2 = Blocked
        public byte State;
    }
}
