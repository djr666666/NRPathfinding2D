
namespace NRPathfinding
{
    /// <summary>
    /// 导航图中的一条有向连接。表示从当前节点通向另一个节点，以及移动代价
    /// </summary>
    public readonly struct NREdge
    {
        // 这条连接指向哪个节点
        public readonly int ToNodeId;
        // 通过这条连接的代价
        public readonly float Cost;
        public NREdge(int toNodeId, float cost)
        {
            ToNodeId = toNodeId;
            Cost = cost;
        }
    }
}

