using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// Experimental grid-portal funnel for Square4 paths. Square8 paths containing diagonal
    /// steps use the existing optimizer until a geometrically valid diagonal corridor is available.
    /// All output segments are conservatively checked against forbidden grid cells.
    /// </summary>
    public static class NRFunnelOptimizer2D
    {
        private struct Portal
        {
            public Vector2 Left, Right;
            public Portal(Vector2 left, Vector2 right) { Left = left; Right = right; }
        }

        public static List<Vector2> Optimize(IReadOnlyList<int> nodeIds, int width,
            NRPathCorridor2D corridor, float fallbackEdgePreference = 1.5f)
        {
            if (nodeIds == null) throw new ArgumentNullException(nameof(nodeIds));
            if (corridor == null) throw new ArgumentNullException(nameof(corridor));
            if (width != corridor.Width) throw new ArgumentException("Grid width mismatch.");
            var fallback = NRPathOptimizer2D.Optimize(nodeIds, width, corridor, fallbackEdgePreference);
            if (nodeIds.Count < 2) return fallback;

            var portals = new List<Portal>(nodeIds.Count + 1);
            int first = nodeIds[0];
            if (!Valid(first, corridor)) return fallback;
            Vector2 start = Center(first, width);
            portals.Add(new Portal(start, start));

            for (int i = 1; i < nodeIds.Count; i++)
            {
                int from = nodeIds[i - 1], to = nodeIds[i];
                if (!Valid(to, corridor)) return fallback;
                int ax = from % width, ay = from / width;
                int bx = to % width, by = to / width;
                int dx = bx - ax, dy = by - ay;
                // A diagonal step shares only a corner, not a positive-width portal.
                // Never invent a portal that could cut through a forbidden corner.
                if (Math.Abs(dx) + Math.Abs(dy) != 1) return fallback;
                Vector2 middle = (Center(from, width) + Center(to, width)) * 0.5f;
                Vector2 side = new Vector2(-dy, dx) * 0.5f;
                // A tiny inset prevents exact obstacle-corner contact from being treated as safe.
                const float inset = 0.0005f;
                Vector2 left = middle + side * (1f - inset * 2f);
                Vector2 right = middle - side * (1f - inset * 2f);
                portals.Add(new Portal(left, right));
            }
            Vector2 goal = Center(nodeIds[nodeIds.Count - 1], width);
            portals.Add(new Portal(goal, goal));
            var result = Pull(portals);
            if (result == null || result.Count < 2) return fallback;
            for (int i = 1; i < result.Count; i++)
                if (!SegmentSafe(result[i - 1], result[i], corridor)) return fallback;
            return result;
        }

        private static bool Valid(int id, NRPathCorridor2D c) =>
            id >= 0 && id < c.Width * c.Height && c.CanStand(id % c.Width, id / c.Width);
        private static Vector2 Center(int id, int width) =>
            new Vector2(id % width + 0.5f, id / width + 0.5f);
        private static float Cross(Vector2 a, Vector2 b, Vector2 c) =>
            (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        private static bool Same(Vector2 a, Vector2 b) => (a - b).sqrMagnitude < 0.00000001f;

        private static List<Vector2> Pull(List<Portal> portals)
        {
            var result = new List<Vector2> { portals[0].Left };
            Vector2 apex = portals[0].Left, left = apex, right = apex;
            int apexIndex = 0, leftIndex = 0, rightIndex = 0;
            int guard = 0;
            for (int i = 1; i < portals.Count; i++)
            {
                if (++guard > portals.Count * portals.Count + 8) return null;
                Vector2 nextLeft = portals[i].Left, nextRight = portals[i].Right;
                if (Cross(apex, right, nextRight) <= 0f)
                {
                    if (Same(apex, right) || Cross(apex, left, nextRight) > 0f)
                    { right = nextRight; rightIndex = i; }
                    else
                    {
                        if (!Same(result[result.Count - 1], left)) result.Add(left);
                        apex = left; apexIndex = leftIndex;
                        left = right = apex; leftIndex = rightIndex = apexIndex;
                        i = apexIndex; continue;
                    }
                }
                if (Cross(apex, left, nextLeft) >= 0f)
                {
                    if (Same(apex, left) || Cross(apex, right, nextLeft) < 0f)
                    { left = nextLeft; leftIndex = i; }
                    else
                    {
                        if (!Same(result[result.Count - 1], right)) result.Add(right);
                        apex = right; apexIndex = rightIndex;
                        left = right = apex; leftIndex = rightIndex = apexIndex;
                        i = apexIndex; continue;
                    }
                }
            }
            Vector2 goal = portals[portals.Count - 1].Left;
            if (!Same(result[result.Count - 1], goal)) result.Add(goal);
            return result;
        }

        // Conservative continuous segment-vs-forbidden-cell check. This is stronger than
        // point sampling but intentionally rejects boundary touching; it is not a physics sweep.
        private static bool SegmentSafe(Vector2 a, Vector2 b, NRPathCorridor2D corridor)
        {
            int minX = Mathf.Max(0, Mathf.FloorToInt(Mathf.Min(a.x, b.x)) - 1);
            int maxX = Mathf.Min(corridor.Width - 1, Mathf.FloorToInt(Mathf.Max(a.x, b.x)) + 1);
            int minY = Mathf.Max(0, Mathf.FloorToInt(Mathf.Min(a.y, b.y)) - 1);
            int maxY = Mathf.Min(corridor.Height - 1, Mathf.FloorToInt(Mathf.Max(a.y, b.y)) + 1);
            if (a.x < 0 || b.x < 0 || a.y < 0 || b.y < 0 ||
                a.x >= corridor.Width || b.x >= corridor.Width ||
                a.y >= corridor.Height || b.y >= corridor.Height) return false;
            for (int y = minY; y <= maxY; y++)
                for (int x = minX; x <= maxX; x++)
                    if (!corridor.CanStand(x, y) && HitsBox(a, b, x, y, x + 1f, y + 1f))
                        return false;
            return true;
        }

        private static bool HitsBox(Vector2 a, Vector2 b, float xmin, float ymin, float xmax, float ymax)
        {
            float t0 = 0f, t1 = 1f;
            Vector2 d = b - a;
            return Clip(-d.x, a.x - xmin, ref t0, ref t1) &&
                   Clip(d.x, xmax - a.x, ref t0, ref t1) &&
                   Clip(-d.y, a.y - ymin, ref t0, ref t1) &&
                   Clip(d.y, ymax - a.y, ref t0, ref t1);
        }
        private static bool Clip(float p, float q, ref float t0, ref float t1)
        {
            if (Mathf.Abs(p) < 0.0000001f) return q >= 0f;
            float r = q / p;
            if (p < 0f) { if (r > t1) return false; if (r > t0) t0 = r; }
            else { if (r < t0) return false; if (r < t1) t1 = r; }
            return true;
        }
    }
}
