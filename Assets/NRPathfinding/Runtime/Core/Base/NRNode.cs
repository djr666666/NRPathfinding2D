
namespace NRPathfinding
{

    //NRNode.cs —— 节点是什么？
    //一个节点不需要保存整张地图，也不需要知道角色是谁。
    public readonly struct NRNode
    {
        // 节点唯一编号
        public readonly int Id;

        public NRNode(int id) => Id = id;
    }

}



