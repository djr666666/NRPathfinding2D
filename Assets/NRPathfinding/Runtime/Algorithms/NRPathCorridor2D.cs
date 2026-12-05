using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>导航格的安全距离场（以格为单位）。0 表示障碍；值越大越远离障碍。
    /// 这是离散通行空间，不是多边形 NavMesh，也不保证道路中心线。</summary>
    public sealed class NRPathCorridor2D
    {
        private readonly bool[] walkable;
        private readonly int[] clearance;
        public readonly int Width;
        public readonly int Height;
        public readonly int AgentRadiusCells;
        public int GetClearance(int x, int y) => Inside(x,y) ? clearance[y * Width + x] : 0;
        public bool CanStand(int x, int y) => Inside(x,y) && walkable[y * Width + x] && clearance[y * Width + x] > AgentRadiusCells;
        public bool Inside(int x,int y) => x >= 0 && y >= 0 && x < Width && y < Height;
        public NRPathCorridor2D(NRWalkabilityData2D data, int agentRadiusCells)
        {
            if (data == null) throw new ArgumentNullException(nameof(data));
            Width = data.Width; Height = data.Height;
            AgentRadiusCells = Mathf.Max(0,agentRadiusCells);
            int n = checked(Width * Height);
            walkable = new bool[n]; clearance = new int[n];
            var queue = new Queue<int>();
            for (int y=0;y<Height;y++) for(int x=0;x<Width;x++)
            {
                int id=y*Width+x;
                walkable[id]=data.IsWalkable(x,y);
                // Treat outside map as obstacle; distance to border is capped below.
                clearance[id]=walkable[id] ? int.MaxValue : 0;
                if(!walkable[id]) queue.Enqueue(id);
            }
            while(queue.Count>0)
            {
                int id=queue.Dequeue(); int x=id%Width,y=id/Width;
                int next=clearance[id]+1;
                if(x>0) Visit(id-1,next);
                if(x<Width-1) Visit(id+1,next);
                if(y>0) Visit(id-Width,next);
                if(y<Height-1) Visit(id+Width,next);
            }
            for(int y=0;y<Height;y++) for(int x=0;x<Width;x++)
            {
                int id=y*Width+x;
                int edge=Mathf.Min(Mathf.Min(x+1,Width-x),Mathf.Min(y+1,Height-y));
                clearance[id]=Mathf.Min(clearance[id],edge);
            }
            void Visit(int id,int distance)
            {
                if(distance>=clearance[id]) return;
                clearance[id]=distance; queue.Enqueue(id);
            }
        }
        /// <summary>沿连续线段做密集采样；使用圆盘格检查，防止简化后穿过红格。
        /// 采样间距是线段长度的 1/8 格。保守判定，不代替运行时 Physics2D 碰撞校验。</summary>
        public bool CanTraverse(Vector2 a, Vector2 b)
        {
            float distance = Mathf.Sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
            return ScanStand(a.x, a.y, b.x, b.y, distance);
        }

        /// <summary>
        /// 一条候选捷径的安全检查和贴边代价。
        /// 安全采样仍是每格 8 次，贴边代价仍是每格 4 次，和原来分成两次走的结果一致。
        /// room 是这条线段还能接受的最大代价；代价已经不可能更低时停止，不把穿墙当成可走。
        /// </summary>
        internal bool TryMeasure(float ax, float ay, float bx, float by, float preference, float room,
            bool checkStand, out float segmentCost)
        {
            float distance = Mathf.Sqrt((ax - bx) * (ax - bx) + (ay - by) * (ay - by));
            segmentCost = distance;
            if (distance >= room) return false;
            if (checkStand && !ScanStand(ax, ay, bx, by, distance)) return false;
            if (preference <= 0f) return true;

            int steps = Mathf.Max(1, Mathf.CeilToInt(distance * 4f));
            float total = 0f;
            float denom = steps + 1f;
            float spanX = bx - ax;
            float spanY = by - ay;
            for (int i = 0; i <= steps; i++)
            {
                float t = i / (float)steps;
                int clearanceValue = ClearanceAt(ax + spanX * t, ay + spanY * t);
                float free = Mathf.Max(0f, clearanceValue - AgentRadiusCells);
                total += 1f / (free * free + 0.5f);
                if (distance * (1f + preference * total / denom) >= room) return false;
            }
            segmentCost = distance * (1f + preference * total / denom);
            return true;
        }

        private bool ScanStand(float ax, float ay, float bx, float by, float distance)
        {
            int steps = Mathf.Max(1, Mathf.CeilToInt(distance * 8f));
            float spanX = bx - ax;
            float spanY = by - ay;
            for (int i = 0; i <= steps; i++)
            {
                float t = i / (float)steps;
                int cx = Mathf.FloorToInt(ax + spanX * t);
                int cy = Mathf.FloorToInt(ay + spanY * t);
                if ((uint)cx >= (uint)Width || (uint)cy >= (uint)Height) return false;
                int id = cy * Width + cx;
                if (!walkable[id] || clearance[id] <= AgentRadiusCells) return false;
            }
            return true;
        }

        private int ClearanceAt(float x, float y)
        {
            int cx = Mathf.FloorToInt(x);
            int cy = Mathf.FloorToInt(y);
            if ((uint)cx >= (uint)Width || (uint)cy >= (uint)Height) return 0;
            return clearance[cy * Width + cx];
        }
        public bool IsWalkable(int x,int y) => Inside(x,y) && walkable[y*Width+x];
    }
}
