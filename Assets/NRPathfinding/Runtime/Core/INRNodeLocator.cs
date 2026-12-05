using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    public interface INRNodeLocator
    {
        void FindCandidates(
            Vector3 worldPosition,
            NRNodeQueryOptions options,
            List<NRNodeLocation> results
        );
    }
}