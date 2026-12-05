using UnityEngine;

namespace NRPathfinding
{
    //已经找到一个具体导航节点，以及它对应的世界位置
    public readonly struct NRNodeLocation
    {
        public readonly int NodeId;
        public readonly Vector3 WorldPosition;

        public NRNodeLocation(
            int nodeId,
            Vector3 worldPosition)
        {
            NodeId = nodeId;
            WorldPosition = worldPosition;
        }
    }
}