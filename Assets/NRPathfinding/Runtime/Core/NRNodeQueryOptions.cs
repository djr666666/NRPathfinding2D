
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 导航节点定位时使用的查询条件。
    /// </summary>
    public readonly struct NRNodeQueryOptions
    {
        // 最大空间搜索距离
        public readonly float MaxDistance;

        // 角色通行类型
        public readonly int AgentTypeId;

        // 是否要求候选节点匹配指定导航表面
        public readonly bool RequireSurfaceMatch;

        // 导航表面的标识
        public readonly int SurfaceId;

        public NRNodeQueryOptions(
            float maxDistance,
            int agentTypeId,
            bool requireSurfaceMatch = false,
            int surfaceId = -1)
        {
            MaxDistance = maxDistance;
            AgentTypeId = agentTypeId;
            RequireSurfaceMatch = requireSurfaceMatch;
            SurfaceId = surfaceId;
        }
    }
}
