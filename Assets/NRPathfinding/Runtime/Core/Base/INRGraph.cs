using System.Collections.Generic;

namespace NRPathfinding
{

    /// <summary>
    /// 通用导航图接口。
    /// 2D、战棋、3D 导航图都实现它。
    /// A* 需要的不是一张图片，而是三个能力：
    /// GetNode()	这个编号对应什么节点？
    ///GetEdges()  从这个节点可以去哪里？代价是多少？
    ///Heuristic() 到终点预计还要付出多少代价？
    /// </summary>
    public interface INRGraph
    {
        /// <summary>
        /// 根据节点 ID 获取节点。
        /// </summary>
        NRNode GetNode(int nodeId);

        /// <summary>
        /// 获取指定节点的所有可通行连接。
        /// </summary>
        void GetEdges(int nodeId,List<NREdge> results);

        /// <summary>
        /// 估算当前节点到目标节点的剩余代价。
        /// </summary>
         float Heuristic( int fromNodeId,int goalNodeId);
    }




}
