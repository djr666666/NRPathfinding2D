
namespace NRPathfinding
{
    /// <summary>
    /// 人工修改导航格子的状态。
    /// </summary>
    public enum NRWalkabilityOverride : byte
    {
        None = 0,       // 没有人工修改，使用自动结果
        Walkable = 1,   // 人工指定可以通行
        Blocked = 2     // 人工指定禁止通行
    }
}
