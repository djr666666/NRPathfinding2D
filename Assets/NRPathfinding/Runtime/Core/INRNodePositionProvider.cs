
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 根据导航节点 ID 获取世界坐标。
    /// </summary>
    public interface INRNodePositionProvider
    {
        Vector3 GetWorldPosition(int nodeId);
    }
}
