using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>按角色半径过滤图节点/连接。仍沿用已有 A*；不修改图算法。
    /// 注意：这里按格子距离保守近似，非精确胶囊体物理检测。</summary>
    public sealed class NRClearanceFilteredGraph2D : INRGraph
    {
        private readonly INRGraph source;
        private readonly NRPathCorridor2D corridor;
        private readonly int width;
        private readonly List<NREdge> temp = new List<NREdge>(8);
        public NRClearanceFilteredGraph2D(INRGraph source, NRPathCorridor2D corridor)
        {
            this.source=source ?? throw new ArgumentNullException(nameof(source));
            this.corridor=corridor ?? throw new ArgumentNullException(nameof(corridor));
            width=corridor.Width;
        }
        public NRNode GetNode(int id) => source.GetNode(id);
        public float Heuristic(int a,int b) => source.Heuristic(a,b);
        public void GetEdges(int id,List<NREdge> results)
        {
            results.Clear();
            if(!corridor.CanStand(id%width,id/width))return;
            source.GetEdges(id,temp);
            foreach(var edge in temp)
            {
                int dest=edge.ToNodeId;
                if(!corridor.CanStand(dest%width,dest/width))continue;
                int x=id%width,y=id/width, nx=dest%width,ny=dest/width;
                if(Math.Abs(nx-x)==1 && Math.Abs(ny-y)==1 &&
                    (!corridor.CanStand(nx,y) || !corridor.CanStand(x,ny)))continue;
                results.Add(edge);
            }
        }
    }
}
