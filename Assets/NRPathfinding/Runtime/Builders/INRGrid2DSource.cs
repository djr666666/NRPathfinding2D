
namespace NRPathfinding
{
    /// <summary>
    /// 二维网格地图数据来源。
    /// 负责告诉 Builder 每个格子是否可以通行。
    /// </summary>
    public interface INRGrid2DSource
    {
        int Width { get; }

        int Height { get; }

        bool IsWalkable(int x, int y);
    }
}
